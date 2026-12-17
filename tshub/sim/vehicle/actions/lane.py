"""
@Author: WANG Maonan
@Date: 2023-08-28 18:24:40
@Description: 离散的车道动作, action = {'lane_change': LaneActionType}
+ 0 keep_lane: 保持车道, 以 ACCEL 加速 (不超过允许速度);
+ 1 slow_down: 保持车道, 以 DECEL 减速 (不低于 MIN_SPEED, 避免停在路中间);
+ 2 change_lane_left / 3 change_lane_right: 变道, 同时以 LANE_CHANGE_DECEL 稍微减速, 更容易找到目标车道的间隙.
速度的变化 = 加速度 × 步长, 见 base.py.
LastEditTime: 2026-11-25
"""

import enum

from tshub.sim.vehicle.actions.base import ACCEL, DECEL, LEFT, RIGHT, VehicleBehavior

MIN_SPEED = 2.0  # 减速的下限 (m/s)
LANE_CHANGE_DECEL = 1.5  # 变道时的减速度 (m/s^2)


class LaneActionType(enum.IntEnum):
    keep_lane = 0
    slow_down = 1
    change_lane_left = 2
    change_lane_right = 3


class LaneAction(VehicleBehavior):
    def execute(self, state, lane_change: int) -> None:
        action = LaneActionType(lane_change)
        if action == LaneActionType.keep_lane:
            self.accelerate(state, ACCEL)
        elif action == LaneActionType.slow_down:
            self.accelerate(state, -DECEL, min_speed=MIN_SPEED)
        else:
            self.accelerate(state, -LANE_CHANGE_DECEL, min_speed=MIN_SPEED)
            self.change_lane(LEFT if action == LaneActionType.change_lane_left else RIGHT, state)
