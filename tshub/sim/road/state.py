"""
@Author: WANG Maonan
@Date: 2026-08-11 10:00:00
@Description: 车道 / 路段的交通状态 (同一套指标的两个粒度)
- https://sumo.dlr.de/docs/TraCI/Lane_Value_Retrieval.html
+ 这里只有每一步变化的动态状态, 从订阅结果更新; 长度、初始限速、车道组成等静态属性在
  scenario.network (tshub.scenario.network) 中, 用相同的 id 查询;
+ 路段 (edge) 由 SUMO 自己聚合, 数量少; 车道 (lane) 能看到左转道排队、直行道畅通这类差异;
+ speed_relative = 平均速度 / 限速, 截断到 [0, 1], 越小越堵. 空车道时 SUMO 的平均速度
  就是限速, 所以空路是 1.0; 车辆的 speedFactor 可能让速度超过限速, 因此向上截断.
LastEditTime: 2026-11-05
"""

from dataclasses import dataclass

import traci.constants as tc

SUBSCRIPTION = {
    tc.LAST_STEP_MEAN_SPEED: "mean_speed",
    tc.LAST_STEP_OCCUPANCY: "occupancy",
    tc.LAST_STEP_VEHICLE_HALTING_NUMBER: "halting_number",
    tc.LAST_STEP_VEHICLE_NUMBER: "vehicle_count",
}


@dataclass
class RoadState:
    id: str
    kind: str  # 'lane' 或 'edge'
    max_speed: float = 0.0
    mean_speed: float = 0.0  # 最近一步的平均速度 (m/s), 空路时等于限速
    occupancy: float = 0.0  # 最近一步的占有率 (0~1)
    halting_number: int = 0  # 最近一步速度 < 0.1 m/s 的车辆数
    vehicle_count: int = 0  # 最近一步的车辆数
    speed_relative: float = 1.0  # 拥堵指数, 1 表示自由流

    def update(self, values, max_speed: float) -> None:
        """根据订阅结果更新, max_speed 为当前限速, 用于计算拥堵指数"""
        for var, value in values.items():
            name = SUBSCRIPTION.get(var)
            if name is not None:
                setattr(self, name, value)
        self.max_speed = max_speed
        self.speed_relative = 1.0
        if max_speed > 0:
            self.speed_relative = max(0.0, min(self.mean_speed / max_speed, 1.0))
