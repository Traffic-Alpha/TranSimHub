"""
@Author: WANG Maonan
@Date: 2023-08-23 15:20:12
@Description: 一辆车的状态, 每一步由 VehicleModule 从 SUMO 的订阅结果更新
LastEditTime: 2026-11-05
"""

from dataclasses import dataclass
from typing import Any

import traci.constants as tc

# 订阅的变量 -> VehicleState 的字段
SUBSCRIPTION = {
    tc.VAR_TYPE: "vehicle_type",
    tc.VAR_LENGTH: "length",
    tc.VAR_WIDTH: "width",
    tc.VAR_POSITION: "position",
    tc.VAR_POSITION3D: "position_3d",
    tc.VAR_ANGLE: "heading",
    tc.VAR_SLOPE: "slope",
    tc.VAR_SPEED: "speed",
    tc.VAR_SPEED_WITHOUT_TRACI: "speed_without_traci",
    tc.VAR_ROAD_ID: "road_id",
    tc.VAR_LANE_ID: "lane_id",
    tc.VAR_LANE_INDEX: "lane_index",
    tc.VAR_LANEPOSITION: "lane_position",
    tc.VAR_EDGES: "route",
    tc.VAR_ROUTE_INDEX: "route_index",
    tc.VAR_WAITING_TIME: "waiting_time",
    tc.VAR_ACCUMULATED_WAITING_TIME: "accumulated_waiting_time",
    tc.VAR_DISTANCE: "distance",
    tc.VAR_CO2EMISSION: "co2_emission",
    tc.VAR_FUELCONSUMPTION: "fuel_consumption",
    tc.VAR_NEXT_TLS: "next_tls",
    tc.VAR_LEADER: "leader",  # 由 subscribeLeader 订阅
}


@dataclass
class VehicleState:
    id: str
    vehicle_type: str = ""  # vType id
    length: float = 0.0  # 车长 (m)
    width: float = 0.0  # 车宽 (m)
    position: tuple[float, float] = (0.0, 0.0)  # 车头中心 (x, y) (m)
    position_3d: tuple[float, float, float] = (0.0, 0.0, 0.0)  # 车头中心 (x, y, z) (m)
    heading: float = 0.0  # SUMO 角度 (°), 正北为 0, 顺时针
    slope: float = 0.0  # 所在位置的道路坡度 (°)
    speed: float = 0.0  # 速度 (m/s)
    speed_without_traci: float = 0.0  # 不受 traci 控制时 SUMO 给出的速度 (m/s)
    road_id: str = ""  # 所在 edge, 路口内部以 ':' 开头
    lane_id: str = ""
    lane_index: int = 0  # 0 是最右侧车道
    lane_position: float = 0.0  # 车头到车道起点的距离 (m)
    route: list[str] = ()  # 路径上的 edge
    route_index: int = 0  # 当前所在的 edge 是 route 中的第几个 (在路口内部时为上一个 edge)
    waiting_time: float = 0.0  # 当前连续等待时间 (s)
    accumulated_waiting_time: float = 0.0  # 累积等待时间 (s)
    distance: float = 0.0  # 行驶距离 (m)
    co2_emission: float = 0.0  # mg/s
    fuel_consumption: float = 0.0  # mg/s
    next_tls: list[tuple] = ()  # 前方信号灯 (tls_id, link_index, distance, state)
    leader: tuple[str, float] | None = (
        None  # 前车 (vehicle_id, gap), gap = 车头到前车车尾的距离 - 自车 minGap; 没有前车时为 None
    )
    collided: bool = False  # 这一步是否发生碰撞 (SUMO 的 collision 检测)
    # -- 以下只对受控车辆有意义 --
    controlled: bool = False  # 是否为受控车辆 (见 VehicleConfig)
    control_mode: str = "sumo"  # 'sumo' 由 SUMO 控制 / 'behavior' 行为级动作 / 'waypoints' 轨迹跟踪
    plan_progress: dict[str, Any] | None = None  # 轨迹跟踪的进度, 见 VehicleModule._plan_progress
    reference_path: list[tuple[float, float]] | None = None  # 沿当前车道与路径向前的车道中心线 (m)

    def update(self, values) -> None:
        """用订阅结果 {var_id: value} 更新状态"""
        for var, value in values.items():
            name = SUBSCRIPTION.get(var)
            if name is not None:
                setattr(self, name, value)
        if self.leader is not None and not self.leader[0]:  # SUMO 没有前车时返回 ('', -1)
            self.leader = None
