"""
@Author: WANG Maonan
@Date: 2023-08-28 19:13:31
@Description: 车辆行为级动作 (变道/速度) 的基类, 底层调用 SUMO 的 changeLane/slowDown,
每个动作持续一个仿真步长 (clock.step_s 秒), 之后控制权回到 SUMO.
+ 速度按加速度变化: v' = clip(v + a * dt, 下限, 允许速度), 所以同一个动作在不同步长下的效果一致
  (受控车辆的 speedMode = 0, SUMO 不再检查加速度, 必须在这里限制);
  允许速度 = 车道限速 × 车辆的 speedFactor (vehicle.getAllowedSpeed);
+ SUMO 的车道序号 0 是最右侧车道, 因此向左变道是 lane_index + 1.
LastEditTime: 2026-11-25
"""

import logging
import math
from abc import ABC, abstractmethod
from typing import Any

logger = logging.getLogger(__name__)

LEFT, RIGHT = 1, -1  # 变道方向, 与 SUMO 的车道序号一致
ACCEL = 2.6  # 加速度 (m/s^2), SUMO passenger 车型的默认 accel
DECEL = 4.5  # 减速度 (m/s^2), SUMO passenger 车型的默认 decel


class VehicleBehavior(ABC):
    def __init__(self, veh_id: str, sumo, clock, cache: dict[Any, Any]) -> None:
        self.veh_id = veh_id
        self.sumo = sumo
        self.clock = clock  # 仿真时钟, 动作持续一个仿真步长
        self.cache = cache  # 所有车辆共用的静态信息 (车道数, 车道允许的车型), 路网不变, 只查询一次
        self.vclass = sumo.vehicle.getVehicleClass(veh_id)

    @abstractmethod
    def execute(self, state, **action) -> None:
        """执行动作, state 为车辆当前的 VehicleState"""

    def set_speed(self, speed: float) -> None:
        """在一个仿真步长内把速度调整到 speed

        用 slowDown(duration=step_s) 而不是 setSpeed: setSpeed 会一直生效, 直到再次调用 setSpeed(-1),
        没有新动作时车辆会一直保持这个速度; slowDown 只在 duration 内生效, 之后速度回到 SUMO 的跟驰模型.
        """
        self.sumo.vehicle.slowDown(self.veh_id, speed, duration=self.clock.step_s)

    def accelerate(self, state, accel: float, min_speed: float = 0.0) -> None:
        """以加速度 accel (m/s^2, 负数为减速) 变化一个步长: v' = clip(v + accel * dt, 下限, 允许速度)"""
        accel = float(accel)
        min_speed = float(min_speed)
        if not math.isfinite(accel) or not math.isfinite(min_speed) or min_speed < 0:
            raise ValueError(f"accel ({accel}) 需要是有限数, min_speed ({min_speed}) 需要是非负有限数.")
        max_speed = self.sumo.vehicle.getAllowedSpeed(self.veh_id)
        speed = state.speed + accel * self.clock.step_s
        floor = min(min_speed, state.speed, max_speed) if accel < 0 else min(min_speed, max_speed)
        self.set_speed(max(floor, min(max_speed, speed)))

    def change_lane(self, direction: int, state) -> None:
        """direction: LEFT(+1) / RIGHT(-1) / 0 (保持当前车道)"""
        if state.road_id.startswith(":"):  # 在路口内部不能变道
            logger.debug(f"SIM: {self.veh_id} in junction {state.road_id}, skip lane change.")
            return
        # 车道编号从右往左 0, 1, ..., n-1, 所以向左 +1, 向右 -1;
        # 目标车道不存在 (已经在最左/最右), 或者不允许这辆车通行 (例如人行道) 时保持当前车道
        target_lane = state.lane_index + direction
        if not self._allowed(state.road_id, target_lane):
            logger.debug(
                f"SIM: {self.veh_id} cannot use lane {target_lane} of {state.road_id}, keep lane {state.lane_index}."
            )
            target_lane = state.lane_index
        # duration 是保持在目标车道的时间, 之后 SUMO 可以再按自己的规则变道
        self.sumo.vehicle.changeLane(self.veh_id, target_lane, duration=self.clock.step_s)

    def _allowed(self, edge_id: str, lane_index: int) -> bool:
        """edge 的第 lane_index 条车道是否存在, 并且允许这辆车的车辆类型"""
        key = ("lanes", edge_id)
        if key not in self.cache:
            self.cache[key] = self.sumo.edge.getLaneNumber(edge_id)
        if not 0 <= lane_index < self.cache[key]:
            return False
        lane_id = f"{edge_id}_{lane_index}"
        if ("disallowed", lane_id) not in self.cache:
            self.cache[("disallowed", lane_id)] = set(self.sumo.lane.getDisallowed(lane_id))
        return self.vclass not in self.cache[("disallowed", lane_id)]
