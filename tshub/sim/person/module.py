"""
@Author: WANG Maonan
@Date: 2023-11-24 15:48:26
@Description: 行人模块, obs['person'] = {person_id: PersonState}
+ 每一步跟随 SUMO 中行人的进入和离开, 用订阅一次拿到所有行人的状态;
+ 受控行人 (见 PersonConfig) 出现在 info['ready']['person'] 中, 其余行人由 SUMO 的行人模型控制;
+ actions['person'] = {person_id: 指令}, 指令可以是:
    - dict, 可以同时给多个关键字, 效果一直保持到被新的指令改变:
        'ignore_red': True / False / 秒数 - 闯红灯: 人行横道红灯亮起不到这么多秒时仍然过街 (True 为一直闯),
                      False 恢复遵守信号; 车辆仍会为已经在人行横道上的行人刹车;
        'speed': m/s - 步行速度, -1 恢复 vType 的速度;
        'walk': [edge, ...] - 从当前位置改走到最后一个 edge (只给终点时自动规划), 'arrival_pos' 为终点位置 (m);
    - Release (tshub.sim.Release): 交还给 SUMO (恢复信号和速度, 路线不变);
  不在路网中或不受控的行人的指令不执行, 记入 info['rejected']['person'] (同步与受控判断见 tshub.sim.dynamic_module).
+ 闯红灯的实现: SUMO 的行人不支持逐人的路口参数, 所以复制行人原来的 vType 为 '<vType>@ignore_red_<秒>',
  设置 jmDriveAfterRedTime (红灯亮起不到这么多秒时仍然通过, 对行人即人行横道), 再把行人换成这个 vType;
  obs 中的 person_type 仍为原来的 vType.
+ 闯红灯事件 (tshub.scenario.events.routes 的 jaywalk) 只记录, 不干预: 行人带 param
  tshub.jaywalk.tl / .link / .crossing (人行横道的信号灯、linkIndex 和 edge), 走上这条人行横道时记下当时的灯色,
  写入 obs 的 jaywalk 字段 (red / yellow / green); 信号由 TSC 控制, 事件不保证一定是红灯. 不需要是受控行人.
LastEditTime: 2026-11-25
"""

import logging
import math
from typing import Any

import numpy as np

from tshub.sim.dynamic_module import DynamicModule
from tshub.sim.person.state import SUBSCRIPTION, TYPE_SUFFIX, PersonState

logger = logging.getLogger(__name__)

IGNORE_RED_ALWAYS = 86400.0  # ignore_red=True: 红灯亮起后一天内都通过, 即一直闯红灯
JAYWALK_PARAM = "tshub.jaywalk"  # 与 sumo_tools.demand.events.JAYWALK_PARAM 相同


class PersonModule(DynamicModule):
    name = "person"

    def __init__(self, sumo, clock, config, seed=None) -> None:
        super().__init__(sumo, clock, config, seed)
        self.base_types: dict[str, str] = {}  # 换成闯红灯 vType 的行人 -> 原来的 vType
        self.red_types: set[str] = set()  # 已经复制好的闯红灯 vType
        self.pending_walk: dict[
            str, dict[str, Any]
        ] = {}  # 在路口内部 (人行横道 / 行人区) 收到的改路线, 到普通 edge 再执行
        self.jaywalkers: dict[
            str, tuple[str, int, str]
        ] = {}  # 闯红灯事件中还没走上人行横道的行人 -> (信号灯, linkIndex, 人行横道)
        self._spawn()
        self.advance()  # reset 时的 obs

    @property
    def domain(self):
        return self.sumo.person

    # ------------------------------------------------------------------
    # 行人的加入, 进入和离开
    # ------------------------------------------------------------------
    def _spawn(self) -> None:
        """加入 PersonConfig.spawn 中的行人: person.add 定义出发位置, 再加一段步行"""
        for person_id, spawn in (self.config.spawn or {}).items():
            edges = self._route(spawn.edges, person_id)
            # 出发时间不晚于当前时间时立即出发 (-3 即 SUMO 的 'now')
            depart = -3 if spawn.depart <= self.clock.time_s else spawn.depart
            self.sumo.person.add(person_id, edges[0], spawn.depart_pos, depart, spawn.ptype)
            self.sumo.person.appendWalkingStage(person_id, edges, self._arrival(spawn.arrival_pos))
            logger.info(f"SIM: Spawn person {person_id} walking {edges[0]} -> {edges[-1]} at {depart}.")

    def _route(self, edges, person_id: str) -> list[str]:
        """步行路线: 只有一个 edge, 或者给出了完整的路线 (3 个以上) 时直接使用; 只给起终点时规划路线 (经过人行横道)"""
        if isinstance(edges, str):
            raise ValueError(f"行人 {person_id}: 步行路线需要是 edge 列表, 不能是字符串 {edges!r}.")
        dedup: list[str] = []
        for edge in edges:
            if not dedup or edge != dedup[-1]:
                dedup.append(edge)
        if not dedup:
            raise ValueError(f"行人 {person_id}: 步行路线不能为空.")
        if len(dedup) == 2:
            stage = self.sumo.simulation.findIntermodalRoute(dedup[0], dedup[-1], modes="")
            if not stage or not stage[0].edges:
                raise ValueError(f"行人 {person_id}: 从 {dedup[0]} 步行到不了 {dedup[-1]}.")
            return list(stage[0].edges)
        return dedup

    @staticmethod
    def _arrival(pos) -> float:
        """终点位置; None 时为 edge 末端 (-1 与 SUMO 的 arrivalPos 默认值相同)"""
        return -1 if pos is None else float(pos)

    @property
    def _controlled_types(self):
        return self.config.controlled_types

    def _object_type(self, state: PersonState) -> str:
        return state.person_type

    def _new_state(self, person_id: str) -> PersonState:
        self.sumo.person.subscribe(person_id, list(SUBSCRIPTION))
        state = PersonState(id=person_id)
        state.update(self.sumo.person.getSubscriptionResults(person_id))
        return state

    def _on_add(self, state: PersonState) -> None:
        self._find_jaywalker(state)

    def _on_remove(self, person_id: str) -> None:
        for records in (self.base_types, self.pending_walk, self.jaywalkers):
            records.pop(person_id, None)

    # ------------------------------------------------------------------
    # 指令
    # ------------------------------------------------------------------
    def _validate_command(self, action):
        if not isinstance(action, dict):
            raise TypeError("Expected a pedestrian command dictionary or Release")
        if action.keys() - {"ignore_red", "speed", "walk", "arrival_pos"}:
            raise KeyError("Unexpected pedestrian action")
        for key in ("speed", "arrival_pos", "ignore_red"):
            if (
                key in action
                and not (key != "speed" and action[key] is None)
                and not math.isfinite(float(action[key]))
            ):
                raise ValueError(f"Invalid {key}")
        if "walk" in action and (not isinstance(action["walk"], (tuple, list)) or not action["walk"]):
            raise ValueError("Expected a nonempty sequence of edges")

    def _command(self, state: PersonState, action: Any) -> None:
        person_id = state.id
        if "ignore_red" in action:
            self._ignore_red(state, action["ignore_red"])
        if "speed" in action:
            speed = float(action["speed"])
            self.sumo.person.setSpeed(person_id, speed)
            state.speed_override = None if speed < 0 else speed
        if "walk" in action:
            walk_edges = list(action["walk"])
            self.pending_walk[person_id] = dict(walk=walk_edges, arrival_pos=action.get("arrival_pos"))
            self._walk(state)

    def _ignore_red(self, state: PersonState, value) -> None:
        """换成闯红灯的 vType (value 为 True 或秒数), False 换回原来的 vType"""
        person_id = state.id
        base = self.base_types.get(person_id, state.person_type)
        if value is None:
            seconds = 0.0
        elif isinstance(value, (bool, np.bool_)):
            seconds = IGNORE_RED_ALWAYS if bool(value) else 0.0
        else:
            seconds = float(value)
        if seconds <= 0:
            if person_id in self.base_types:
                self.sumo.person.setType(person_id, self.base_types.pop(person_id))
            state.ignore_red = 0.0
            return
        red_type = f"{base}{TYPE_SUFFIX}{seconds:g}"
        if red_type not in self.red_types:
            self.sumo.vehicletype.copy(base, red_type)
            self.sumo.vehicletype.setParameter(red_type, "junctionModel.jmDriveAfterRedTime", f"{seconds:g}")
            self.red_types.add(red_type)
        self.sumo.person.setType(person_id, red_type)
        self.base_types[person_id] = base
        state.ignore_red = seconds

    def _walk(self, state: PersonState) -> None:
        """改走路线: 清除后续阶段、追加新步行阶段并删掉当前这一段; 在路口内部时等到普通 edge

        walk 只给终点时从当前 edge 规划; 给了起终点时先规划起点到终点, 当前不在起点时再从当前 edge 规划到起点.
        """
        person_id = state.id
        road = self.sumo.person.getRoadID(person_id)
        if not road or road.startswith(":"):
            return
        request = self.pending_walk.pop(person_id)
        edges = self._route(request["walk"], person_id)
        if edges[0] != road:
            edges = self._route([road, edges[0]], person_id)[:-1] + edges
        # 先倒序清除 stage 1 .. remaining-1 的未来阶段, 避免新步行被追加到旧阶段之后
        remaining = self.sumo.person.getRemainingStages(person_id)
        for stage_idx in range(remaining - 1, 0, -1):
            self.sumo.person.removeStage(person_id, stage_idx)
        self.sumo.person.appendWalkingStage(person_id, edges, self._arrival(request["arrival_pos"]))
        self.sumo.person.removeStage(person_id, 0)

    def _release(self, state: PersonState) -> None:
        """交还给 SUMO: 恢复原来的 vType (遵守信号) 和速度, 路线不变"""
        person_id = state.id
        if person_id in self.base_types:
            self.sumo.person.setType(person_id, self.base_types.pop(person_id))
        self.sumo.person.setSpeed(person_id, -1)
        self.pending_walk.pop(person_id, None)
        state.ignore_red, state.speed_override = 0.0, None

    # ------------------------------------------------------------------
    # BaseModule
    # ------------------------------------------------------------------
    def advance(self) -> None:
        """simulationStep 之后: 读取行人的新状态, 记录闯红灯事件, 执行等待中的改路线"""
        self._sync()
        self._record_jaywalkers()
        for person_id in list(self.pending_walk):  # 收到改路线时在路口内部的行人
            if person_id in self.objects:
                self._walk(self.objects[person_id])

    # ------------------------------------------------------------------
    # 闯红灯事件
    # ------------------------------------------------------------------
    def _find_jaywalker(self, state: PersonState) -> None:
        """新出现的行人带 tshub.jaywalk.* param 时记下他要过的人行横道"""
        tl = self.sumo.person.getParameter(state.id, f"{JAYWALK_PARAM}.tl")
        if tl:
            link = int(self.sumo.person.getParameter(state.id, f"{JAYWALK_PARAM}.link"))
            crossing = self.sumo.person.getParameter(state.id, f"{JAYWALK_PARAM}.crossing")
            self.jaywalkers[state.id] = (tl, link, crossing)
            state.jaywalk = "approaching"

    def _record_jaywalkers(self) -> None:
        """闯红灯的行人走上人行横道时记下灯色 (r/R 红, y/Y 黄, 其余为绿)"""
        lights = {}
        for person_id, (tl, link, crossing) in list(self.jaywalkers.items()):
            state = self.objects[person_id]
            if state.road_id != crossing:
                continue
            if tl not in lights:
                lights[tl] = self.sumo.trafficlight.getRedYellowGreenState(tl)
            light = lights[tl][link]
            # r/R 红灯, u 红黄灯 (仍禁止通行), y/Y 黄灯, g/G 绿灯
            if light in "rRu":
                state.jaywalk = "red"
            elif light in "yY":
                state.jaywalk = "yellow"
            elif light in "gG":
                state.jaywalk = "green"
            else:
                state.jaywalk = "red"
            del self.jaywalkers[person_id]
            logger.info(f"SIM: Jaywalk {person_id} entered {crossing} on {state.jaywalk}.")
