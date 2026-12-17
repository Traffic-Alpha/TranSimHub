"""
@Author: WANG Maonan
@Date: 2023-08-28 18:24:56
@Description: 变道 + 连续速度, action = {'lane_change': LaneChangeActionType, 'target_speed': float}
+ lane_change: -1 由 SUMO 决定 / 0 保持 / 1 向左 / 2 向右;
+ target_speed: 目标速度 (m/s), -1 表示由 SUMO 决定; 一个步长内的变化不超过 ACCEL / DECEL × 步长, 也不超过允许速度.
LastEditTime: 2026-11-25
"""

import enum
import math

from tshub.sim.vehicle.actions.base import ACCEL, DECEL, LEFT, RIGHT, VehicleBehavior


class LaneChangeActionType(enum.IntEnum):
    default = -1
    keep_lane = 0
    change_lane_left = 1
    change_lane_right = 2


_DIRECTION = {
    LaneChangeActionType.keep_lane: 0,
    LaneChangeActionType.change_lane_left: LEFT,
    LaneChangeActionType.change_lane_right: RIGHT,
}


class LaneWithContinuousSpeedAction(VehicleBehavior):
    def execute(self, state, lane_change: int, target_speed: float) -> None:
        lane_change = LaneChangeActionType(lane_change)
        target_speed = float(target_speed)
        if not math.isfinite(target_speed):
            raise ValueError(f"target_speed 需要是有限数, 现在是 {target_speed}.")
        if target_speed != -1 and target_speed < 0:
            raise ValueError(f"target_speed 需要 >= 0 或为 -1 (交由 SUMO 控制), 现在是 {target_speed}.")
        if lane_change in _DIRECTION:
            self.change_lane(_DIRECTION[lane_change], state)
        if target_speed != -1:
            # 加速度 = (目标速度 - 当前速度) / 步长, 限制在 [-DECEL, ACCEL]
            accel = (target_speed - state.speed) / self.clock.step_s
            self.accelerate(state, max(-DECEL, min(ACCEL, accel)))
