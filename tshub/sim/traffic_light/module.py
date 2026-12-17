"""
@Author: WANG Maonan
@Date: 2023-08-25 11:23:21
@Description: 信号灯模块, obs['traffic_light'] = {tls_id: TrafficLightState}
+ actions['traffic_light'] = {tls_id: action}, 格式由 TrafficLightConfig.action_type 决定; 只有 info['ready']['traffic_light']
  中的信号灯会执行动作, 其余的 (还没到决策时间) 不执行, 记入 info['rejected']['traffic_light'];
+ movement 的定义见 tshub.scenario.network.movements, 与 env.network.tls[id].movement_ids 相同;
+ movement 的交通状态来自 e2 探测器, 探测器 id 需要为 e2det--tlsID--fromEdge--fromLane--directions
  (见 tshub.scenario.detectors), 没有探测器的信号灯这部分特征保持为 0;
+ 占有率与 lane / edge 模块一样为 0 ~ 1 (SUMO 的 e2 探测器给出的是百分比).
LastEditTime: 2026-11-25
"""

import logging
import math
from collections import defaultdict
from typing import Any

import traci.constants as tc

from tshub.sim.base_module import BaseModule, state_dict
from tshub.sim.traffic_light.actions import TLS_ACTIONS, DurationTLS
from tshub.sim.traffic_light.state import TrafficLightState
from tshub.sim.utils.log import dict_to_str

logger = logging.getLogger(__name__)

# e2 探测器订阅的变量 -> 特征名
DETECTOR_VARIABLES = {
    tc.LAST_STEP_VEHICLE_ID_LIST: "last_step_vehicle_id_list",
    tc.LAST_STEP_MEAN_SPEED: "last_step_mean_speed",
    tc.JAM_LENGTH_VEHICLE: "jam_length_vehicle",
    tc.JAM_LENGTH_METERS: "jam_length_meters",
    tc.LAST_STEP_OCCUPANCY: "last_step_occupancy",  # 百分比, 写入 obs 时除以 100; 车辆之间有间隔, 排满时也不会到 1
}
# 信号灯订阅的变量: 当前灯色, 当前相位结束的时间, 当前相位编号
TLS_VARIABLES = [tc.TL_RED_YELLOW_GREEN_STATE, tc.TL_NEXT_SWITCH, tc.TL_CURRENT_PHASE]
_LIST_FEATURES = (
    "last_step_vehicle_id_list",
    "last_step_mean_speed",
    "jam_length_vehicle",
    "jam_length_meters",
    "last_step_occupancy",
)

_STATIC_FIELDS = (
    "movement_ids",
    "movement_directions",
    "movement_lane_ids",
    "movement_lane_numbers",
    "phase2movements",
    "fromEdge_toEdge",
    "in_roads",
    "out_roads",
    "roads_lanes",
    "in_road_stop_line",
    "in_roads_heading",
    "out_roads_heading",
)


class TrafficLightModule(BaseModule):
    name = "traffic_light"

    def __init__(self, sumo, clock, config, seed=None) -> None:
        super().__init__(sumo, clock, config, seed)
        if config.action_type not in TLS_ACTIONS:
            raise ValueError(f"信号灯动作只支持 {list(TLS_ACTIONS)}, 现在是 {config.action_type}.")
        controller_type = TLS_ACTIONS[config.action_type]
        # e2 探测器 (lanearea) 在仿真中不变, 创建时订阅一次, 之后每一步一次 getAllSubscriptionResults 读取全部
        for e2_id in self.sumo.lanearea.getIDList():
            self.sumo.lanearea.subscribe(e2_id, list(DETECTOR_VARIABLES))

        self.controllers = {}  # tls_id -> 动作控制器 (actions.BaseTLS)
        self.states: dict[str, TrafficLightState] = {}
        tls_ids = config.ids if config.ids is not None else list(sumo.trafficlight.getIDList())
        for tls_id in tls_ids:
            controller = controller_type(tls_id, sumo, clock, config)
            # 改写信号灯方案 (插入黄灯 / 设置初始绿灯), 见 actions/phase_base.py, actions/duration_base.py
            controller.build_phases()
            self.controllers[tls_id] = controller
            # 静态字段 (movement / phase 结构) 只在这里从控制器复制一次
            self.states[tls_id] = TrafficLightState(
                id=tls_id,
                action_type=config.action_type,
                **{name: getattr(controller, name) for name in _STATIC_FIELDS},
            )
            sumo.trafficlight.subscribe(tls_id, TLS_VARIABLES)
            logger.info(f"SIM: Init Traffic Light {tls_id}.")
            logger.debug(f"SIM: Phase to Movement: \n{dict_to_str(controller.phase2movements)}")
        self._update_states()

    @staticmethod
    def _movement_data(raw_data) -> dict[str, dict[str, dict[str, Any]]]:
        """把每个探测器 (车道) 的数据汇总到 movement: {junction: {movement_id: {feature: value}}}.
        一个 movement 有多条车道时, 数值取平均, 车辆列表合并; 多功能车道 (例如 'rs') 计入每个方向.
        """
        sums = defaultdict(lambda: defaultdict(lambda: defaultdict(float)))
        counts = defaultdict(lambda: defaultdict(int))
        speed_sums = defaultdict(lambda: defaultdict(float))
        speed_counts = defaultdict(lambda: defaultdict(int))
        has_speed = defaultdict(lambda: defaultdict(bool))
        vehicles = defaultdict(lambda: defaultdict(list))
        for detector_id, values in raw_data.items():
            # 探测器 id: e2det--tlsID--fromEdge--fromLane--directions
            #   例如 'e2det--J1--E0--E0_1--rs' 表示 J1 路口 E0 进口的 1 号车道, 这条车道可以右转和直行
            parts = detector_id.split("--")
            if len(parts) < 5:
                continue  # 不是按 tshub 规则命名的探测器
            junction_id, edge_id, directions = parts[1], parts[2], parts[4]
            # 多功能车道 ('rs') 同时属于 'E0--r' 和 'E0--s' 两个 movement
            for direction in directions:
                movement_id = f"{edge_id}--{direction}"
                counts[junction_id][movement_id] += 1
                for var, value in values.items():
                    name = DETECTOR_VARIABLES.get(var)
                    if name == "last_step_vehicle_id_list":
                        vehicles[junction_id][movement_id].extend(value)
                    elif name == "last_step_mean_speed":
                        # E2 探测器无车时返回 -1.0, 不混入活跃车道的平均速度计算
                        has_speed[junction_id][movement_id] = True
                        if value >= 0:
                            speed_sums[junction_id][movement_id] += value
                            speed_counts[junction_id][movement_id] += 1
                    elif name == "last_step_occupancy":
                        sums[junction_id][movement_id][name] += value / 100  # 百分比 -> 0 ~ 1
                    elif name is not None:
                        sums[junction_id][movement_id][name] += value
        # movement 的特征 = 其所有车道探测器数值的算术平均: x_m = (1 / n_m) * sum_{lane in m} x_lane
        # (排队长度也取平均, 表示每条车道的平均排队; 车辆列表则是所有车道的合并)
        output = {}
        for junction_id, movements in counts.items():
            output[junction_id] = {}
            for movement_id, n in movements.items():
                data = {name: v / n for name, v in sums[junction_id][movement_id].items()}
                if has_speed[junction_id][movement_id]:
                    sc = speed_counts[junction_id][movement_id]
                    data["last_step_mean_speed"] = (
                        speed_sums[junction_id][movement_id] / sc if sc > 0 else -1.0
                    )
                data["last_step_vehicle_id_list"] = vehicles[junction_id][movement_id]
                output[junction_id][movement_id] = data
        return output

    def advance(self) -> None:
        """simulationStep 之后: 黄灯时间到了切换为绿灯, 再更新状态.
        在这里 (而不是下一步的 before_step) 切换: 对 SUMO 的效果相同 (都在下一次 simulationStep 之前),
        但这一步的 obs 就是接下来一个步长中的灯色; 否则步长 1 s 时 obs 会晚 1 s 才变成绿灯.
        每一步都会检查, 与这一步是否收到动作无关.
        """
        switched = {tls_id for tls_id, controller in self.controllers.items() if controller.update()}
        self._update_states(switched)

    def _update_states(self, switched=()) -> None:
        """更新每个信号灯的动态信息; 列表每一步新建, 不修改上一步 obs 中的列表

        灯色与剩余时间用订阅读取 (simulationStep 时的值); 这一步刚切换过相位的信号灯 (switched) 直接查询新的值.
        """
        data = self._movement_data(self.sumo.lanearea.getAllSubscriptionResults())
        signals = dict(self.sumo.trafficlight.getAllSubscriptionResults())
        for tls_id in switched:
            signals[tls_id] = {
                tc.TL_RED_YELLOW_GREEN_STATE: self.sumo.trafficlight.getRedYellowGreenState(tls_id),
                tc.TL_NEXT_SWITCH: self.sumo.trafficlight.getNextSwitch(tls_id),
                tc.TL_CURRENT_PHASE: self.sumo.trafficlight.getPhase(tls_id),
            }
        for tls_id, controller in self.controllers.items():
            state = self.states[tls_id]
            tls_data = data.get(tls_id, {})
            # 按 movement_ids 的顺序写入列表特征, 没有探测器的 movement 保持上一次的值 (初始为 0)
            for name in _LIST_FEATURES:
                old = getattr(state, name)
                setattr(
                    state,
                    name,
                    [tls_data.get(m, {}).get(name, old[i]) for i, m in enumerate(state.movement_ids)],
                )
            signal = signals.get(tls_id, {})
            if isinstance(controller, DurationTLS) and tc.TL_CURRENT_PHASE in signal:
                state.this_phase_index = controller.current_phase(signal[tc.TL_CURRENT_PHASE])
            else:
                state.this_phase_index = controller.current_phase()
            # this_phase[i] = 当前绿灯相位是否放行第 i 个 movement (黄灯期间已经是下一个相位的编号)
            green = set(controller.phase2movements.get(state.this_phase_index, ()))
            state.this_phase = [m in green for m in state.movement_ids]
            state.can_perform_action = controller.can_perform_action()
            # SPaT (signal phase and timing): 当前灯色与本相位的剩余时间 = nextSwitch - 当前时间
            state.signal_state = signal.get(tc.TL_RED_YELLOW_GREEN_STATE, state.signal_state)
            yellow_end_ms = getattr(controller, "yellow_end_ms", None)
            if yellow_end_ms is not None:
                state.time_to_switch = max(0.0, (yellow_end_ms - self.clock.now_ms) / 1000)
            else:
                state.time_to_switch = max(
                    0.0, signal.get(tc.TL_NEXT_SWITCH, self.clock.time_s) - self.clock.time_s
                )

    def observe(self) -> dict[str, dict[str, Any]]:
        return {tls_id: state_dict(state) for tls_id, state in self.states.items()}

    def prepare(self, actions):
        for name, action in actions.items():
            control = self.controllers[name]
            if action is None or not self.states[name].can_perform_action:
                continue
            kind = self.config.action_type
            if kind == "next_or_not":
                if action not in (0, 1):
                    raise ValueError("Expected keep (0) or switch (1)")
            elif kind.startswith("choose_next_phase"):
                if int(action) != action or not 0 <= action < control.num_green_phases:
                    raise ValueError(f"Invalid phase {action} for {name}")
            elif kind == "adjust_cycle_duration":
                if len(action) != len(control.green_durations()) or not all(
                    math.isfinite(float(x)) for x in action
                ):
                    raise ValueError("Expected one finite adjustment per green phase")
            elif not math.isfinite(float(action)):
                raise ValueError("Duration must be finite")

        return actions

    def apply(self, actions: dict[str, Any]) -> None:
        for tls_id, action in actions.items():
            if action is None:
                continue
            # 还没到决策时间的信号灯不执行动作 (记入 info['rejected']), 因此联合控制时可以每一步都给所有信号灯动作,
            # 或者只给 info['ready']['traffic_light'] 中的信号灯
            if self.states[tls_id].can_perform_action:
                self.controllers[tls_id].set_next_phases(action)
            else:
                self.reject(tls_id)

    def ready(self) -> list[str]:
        return [tls_id for tls_id, state in self.states.items() if state.can_perform_action]
