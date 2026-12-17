"""
@Author: WANG Maonan
@Date: 2023-08-25 17:57:35
@Description: 车辆的动作, 每种动作一个文件 (动作的格式 + 执行方式)
行为级动作 (由 SUMO 执行, 只持续一个步长), VehicleConfig.action_type 从 BEHAVIORS 中选择, 动作是 dict:
+ lane.py: {'lane_change': LaneActionType}, 变道由 tshub 控制, 速度由 SUMO 控制;
+ speed.py: {'speed_action': SpeedActionType}, 速度由 tshub 控制, 变道由 SUMO 控制;
+ lane_continuous_speed.py: {'lane_change': ..., 'target_speed': float}.
轨迹级动作 (每辆车可以单独使用, 不受 action_type 限制):
+ waypoints.py: Waypoints, 持续到被新的动作替换; 由 tracking/ 中的跟踪器 (TRACKERS) 执行;
Release (交还给 SUMO) 车辆和行人共用, 见 tshub.sim.Release.
LastEditTime: 2026-11-25
"""

from tshub.sim.vehicle.actions.base import ACCEL, DECEL, LEFT, RIGHT, VehicleBehavior
from tshub.sim.vehicle.actions.lane import LaneAction, LaneActionType
from tshub.sim.vehicle.actions.lane_continuous_speed import (
    LaneChangeActionType,
    LaneWithContinuousSpeedAction,
)
from tshub.sim.vehicle.actions.speed import SpeedAction, SpeedActionType
from tshub.sim.vehicle.actions.tracking import TRACKERS, BicycleParams, Plan, Tracker
from tshub.sim.vehicle.actions.waypoints import Waypoints

__all__ = [
    "ACCEL",
    "BEHAVIORS",
    "BicycleParams",
    "DECEL",
    "LEFT",
    "LaneAction",
    "LaneActionType",
    "LaneChangeActionType",
    "LaneWithContinuousSpeedAction",
    "Plan",
    "RIGHT",
    "SpeedAction",
    "SpeedActionType",
    "TRACKERS",
    "Tracker",
    "VehicleBehavior",
    "Waypoints",
]

BEHAVIORS = {
    "lane": LaneAction,
    "speed": SpeedAction,
    "lane_continuous_speed": LaneWithContinuousSpeedAction,
}
