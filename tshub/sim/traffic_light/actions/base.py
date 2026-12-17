"""
@Author: WANG Maonan
@Date: 2023-08-25 17:11:46
@Description: 信号灯动作的基类: 路口的静态结构 (movement / phase) + 所有动作类型共用的计时
+ movement = 进口路段 + 转向, 例如 'E0--s' 表示从 E0 驶入后直行, 定义见 tshub.scenario.network.movements
  (与 env.network.tls[id].movement_ids 相同);
+ phase 由若干 movement 组成, 见 phase2movements;
+ 两类动作 (子类) 改写信号灯方案的方式不同, 见 build_phases:
    phase_base.PhaseTLS: 切换相位类 (next_or_not / choose_next_phase / choose_next_phase_syn),
        方案改写为「只有绿灯 + 两两之间的黄灯」, 由 tshub 调用 setPhase 切换;
    duration_base.DurationTLS: 调整时长类 (adjust_cycle_duration / set_phase_duration),
        保留原来的相位顺序, 由 SUMO 按方案切换, tshub 只修改时长.
LastEditTime: 2026-11-25
"""

import logging
import math
from abc import ABC, abstractmethod

from tshub.scenario.network.movements import Link, is_signal_lane, movement_structure
from tshub.sim.clock import to_ms

logger = logging.getLogger(__name__)


def is_green_phase(state: str) -> bool:
    """绿灯相位: 含有 'G' 且不含黄灯 ('y' / 'Y'); 只有 'g' 或局部黄灯 (如 'GGGyyyrrr') 不算绿灯相位"""
    return "G" in state and "y" not in state and "Y" not in state


def green_states(phases) -> list[str]:
    """绿灯相位 (含有 'G' 且不含黄灯) 的 state, 按方案中的顺序"""
    return [p.state for p in phases if is_green_phase(p.state)]


class BaseTLS(ABC):
    """一个信号灯的控制器. 时间都是秒, 统一从 clock 读取

    计时 (所有动作类型共用):
    + schedule_next_action(after_s): after_s 秒之后可以再做动作;
    + can_perform_action(): 是否到了可以做动作的时间.
    当前的绿灯相位: current_phase(), 写入 obs 的 this_phase_index (黄灯期间为下一个绿灯相位).
    """

    def __init__(self, tls_id: str, sumo, clock, config) -> None:
        if not math.isfinite(config.yellow_time) or config.yellow_time < 0:
            raise ValueError(f"TrafficLightConfig.yellow_time 需要是非负有限数, 现在是 {config.yellow_time}.")
        if config.decision_interval is not None and (
            not math.isfinite(config.decision_interval) or config.decision_interval <= 0
        ):
            raise ValueError(
                f"TrafficLightConfig.decision_interval 需要是正有限数或 None, 现在是 {config.decision_interval}."
            )
        self.id = tls_id
        self.sumo = sumo
        self.clock = clock
        self.decision_interval = config.decision_interval  # 两次动作之间的时间 (秒)
        self.yellow_time = config.yellow_time  # 黄灯时间 (秒)
        self.program_id = sumo.trafficlight.getProgram(tls_id)  # 当前的信号灯方案
        self.phase_index = 0  # 当前的绿灯相位 (动作中的相位编号)
        self.num_green_phases = 0  # 绿灯相位的个数, build_phases 时计算
        # 下一次可以做动作的时间 (毫秒): 从仿真开始的时间起算 (begin_time 可以不是 0), 一开始就可以做动作
        self.next_action_ms = clock.now_ms
        self._read_structure()

    @abstractmethod
    def build_phases(self) -> None:
        """改写信号灯方案, 在创建后调用一次"""

    @abstractmethod
    def set_next_phases(self, action) -> None:
        """执行一次信号灯动作"""

    def update(self) -> bool:
        """每一步 simulationStep 之后调用 (不论有没有动作), 例如黄灯时间到了切换为绿灯; 改变了相位时返回 True"""
        return False

    def current_phase(self) -> int:
        """当前的绿灯相位编号"""
        return self.phase_index

    def _current_logic(self):
        """当前 program 的信号灯方案"""
        for logic in self.sumo.trafficlight.getAllProgramLogics(self.id):
            if logic.programID == self.program_id:
                return logic
        raise ValueError(f"信号灯 {self.id} 没有 program {self.program_id}.")

    # ------------------------------------------------------------------
    # 计时
    # ------------------------------------------------------------------
    @property
    def next_action_time(self) -> float:
        """下一次可以做动作的时间 (秒)"""
        return self.next_action_ms / 1000

    @next_action_time.setter
    def next_action_time(self, seconds: float) -> None:
        self.next_action_ms = to_ms(seconds)

    def can_perform_action(self) -> bool:
        """是否到了可以做动作的时间, 用整数毫秒比较, 避免 0.1 + 0.2 != 0.3 这类浮点误差导致错过决策时刻"""
        return self.clock.now_ms >= self.next_action_ms

    def schedule_next_action(self, after_s: float) -> None:
        """after_s 秒之后可以再做动作"""
        self.next_action_ms = self.clock.now_ms + to_ms(after_s)

    # ------------------------------------------------------------------
    # 路口的静态结构
    # ------------------------------------------------------------------
    def _links(self) -> list[Link | None]:
        """信号灯控制的 link, 第 i 个对应 state 的第 i 个字母; 空连接和人行道为 None

        getControlledLinks 给出每个 link 的 [(fromLane, toLane, viaLane)], 转向从 fromLane 的 getLinks 中查找
        (getLinks 返回 (toLane, hasPrio, isOpen, hasFoe, viaLane, state, direction, length)).
        """
        links: list[Link | None] = []
        lane = self.sumo.lane
        for connection in self.sumo.trafficlight.getControlledLinks(self.id):
            if not connection or not is_signal_lane(lane.getAllowed(connection[0][0])):
                links.append(None)
                continue
            from_lane, to_lane, via = connection[0]
            direction = next((link[6] for link in lane.getLinks(from_lane) if link[0] == to_lane), None)
            if direction is None:
                logger.warning(
                    f"SIM: {self.id} link {from_lane} -> {to_lane} not found in lane.getLinks, skip."
                )
                links.append(None)
                continue
            links.append(
                Link(lane.getEdgeID(from_lane), lane.getEdgeID(to_lane), from_lane, to_lane, via, direction)
            )
        return links

    def _read_structure(self) -> None:
        """从信号灯控制的 link 得到 movement, 进出口路段, 以及每个绿灯相位放行的 movement"""
        self.links = self._links()
        m = movement_structure(self.links)
        self.movements = m
        self.movement_ids = m.movement_ids
        self.movement_directions = m.movement_directions
        self.fromEdge_toEdge = m.fromEdge_toEdge
        self.movement_lane_ids = m.movement_lane_ids
        self.movement_lane_numbers = {k: len(lanes) for k, lanes in m.movement_lane_ids.items()}
        self.in_roads, self.out_roads, self.roads_lanes = m.in_roads, m.out_roads, m.roads_lanes
        # 路段的角度, 例如可以按这个角度布置路口的摄像头
        self.in_roads_heading = {edge: self.sumo.edge.getAngle(edge) for edge in self.in_roads}
        self.out_roads_heading = {edge: self.sumo.edge.getAngle(edge) for edge in self.out_roads}
        # 车道 shape 的最后一个点就是车道中心线与停止线的交点
        self.in_road_stop_line = {
            edge: [tuple(self.sumo.lane.getShape(lane)[-1]) for lane in self.roads_lanes[edge]]
            for edge in self.in_roads
        }
        # 每个绿灯相位 (按方案中的顺序编号) 放行 ('G') 的 movement, 例如:
        #    {0: ['gsndj_n7--r', 'gsndj_n7--s', ...], 1: ['gsndj_n7--l', 'gsndj_s4--l'], ...}
        self.phase2movements = {
            phase_id: m.phase_movements(self.links, state)
            for phase_id, state in enumerate(green_states(self._current_logic().phases))
        }
