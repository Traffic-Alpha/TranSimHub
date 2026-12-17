"""
@Author: WANG Maonan
@Date: 2023-08-25 11:22:43
@Description: 一个信号灯的状态
+ 静态信息 (路口结构, movement 与 phase 的关系) 在创建时从控制器读取一次;
  phase 的组成依赖当前的信号灯方案, 所以放在这里; 路网层面的连接关系 (相邻信号灯, 上下游路段) 见 env.network.tls;
+ 动态信息 (每个 movement 的探测器数据, 当前相位, 是否可以做动作) 每一步更新.
每个 movement 的 id 为 f'{fromEdge}--{direction}' (见 tshub.scenario.network.movements), 列表类特征按 movement_ids 的顺序排列.
LastEditTime: 2026-11-25
"""

from dataclasses import dataclass, field


@dataclass
class TrafficLightState:
    id: str
    action_type: str
    # -- 静态信息 --
    movement_ids: list[str]  # 路口所有的 movement
    movement_directions: dict[str, str]  # movement -> 方向 (s/l/r/t)
    movement_lane_ids: dict[str, list[str]]  # movement 包含的进口车道
    movement_lane_numbers: dict[str, int]  # movement 包含的进口车道数
    phase2movements: dict[int, list[str]]  # 每个绿灯相位放行的 movement
    fromEdge_toEdge: dict[str, list[str]]  # movement -> [fromEdge, toEdge, fromLane, toLane]
    in_roads: list[str]  # 进口 edge
    out_roads: list[str]  # 出口 edge
    roads_lanes: dict[str, list[str]]  # 每个 edge 的车道
    in_road_stop_line: dict[str, list[tuple[float, float]]]  # 进口 edge 每条车道停止线中心的坐标
    in_roads_heading: dict[str, float]  # 进口 edge 的角度
    out_roads_heading: dict[str, float]  # 出口 edge 的角度
    # -- 动态信息 (按 movement_ids 的顺序) --
    last_step_vehicle_id_list: list[list[str]] = field(default_factory=list)
    last_step_mean_speed: list[float] = field(default_factory=list)
    jam_length_vehicle: list[float] = field(default_factory=list)
    jam_length_meters: list[float] = field(default_factory=list)
    last_step_occupancy: list[float] = field(default_factory=list)  # 0 ~ 1, 与 lane / edge 模块相同
    this_phase_index: int = 0  # 当前绿灯相位 (黄灯期间为下一个绿灯相位)
    this_phase: list[bool] = field(default_factory=list)  # 当前相位放行的 movement
    can_perform_action: bool = False  # 这一步是否可以做动作
    signal_state: str = ""  # 每个 link 的灯色 (SUMO 的 r/y/g/G 字符串, 第 i 个字符对应 link index i)
    time_to_switch: float = 0.0  # 当前 SUMO 相位 (含黄灯) 还剩多少秒结束 (SPaT 的 likelyTime)

    def __post_init__(self) -> None:
        n = len(self.movement_ids)
        for name in (
            "last_step_mean_speed",
            "jam_length_vehicle",
            "jam_length_meters",
            "last_step_occupancy",
        ):
            if not getattr(self, name):
                setattr(self, name, [0.0] * n)
        if not self.last_step_vehicle_id_list:
            self.last_step_vehicle_id_list = [[] for _ in range(n)]
        if not self.this_phase:
            self.this_phase = [False] * n
