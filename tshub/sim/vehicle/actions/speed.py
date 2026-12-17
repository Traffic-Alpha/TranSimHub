"""
@Author: WANG Maonan
@Date: 2024-08-11 18:38:39
@Description: 离散的速度动作, 变道由 SUMO 控制, action = {'speed_action': SpeedActionType}
+ 0 accelerate: 以 acceleration_rate 加速 (不超过允许速度);
+ 1 decelerate: 以 acceleration_rate 减速 (不低于 MIN_SPEED);
+ 2 maintain_speed: 保持当前速度.
速度的变化 = 加速度 × 步长, 见 base.py.
LastEditTime: 2026-11-25
"""

import enum
import math

from tshub.sim.vehicle.actions.base import VehicleBehavior

MIN_SPEED = 1.0  # 减速的下限 (m/s)


class SpeedActionType(enum.IntEnum):
    accelerate = 0
    decelerate = 1
    maintain_speed = 2


class SpeedAction(VehicleBehavior):
    def execute(self, state, speed_action: int, acceleration_rate: float = 2.0) -> None:
        """acceleration_rate: 加速度 (m/s^2)"""
        action = SpeedActionType(speed_action)
        acceleration_rate = float(acceleration_rate)
        if not math.isfinite(acceleration_rate) or acceleration_rate < 0:
            raise ValueError(f"acceleration_rate 需要是非负有限数, 现在是 {acceleration_rate}.")
        if action == SpeedActionType.accelerate:
            self.accelerate(state, acceleration_rate)
        elif action == SpeedActionType.decelerate:
            self.accelerate(state, -acceleration_rate, min_speed=MIN_SPEED)
        else:  # 不给速度时 SUMO 会按跟驰模型改变速度, 所以保持也要设置
            self.accelerate(state, 0.0)
