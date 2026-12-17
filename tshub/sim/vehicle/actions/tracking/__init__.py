"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: Waypoints 的执行 (指令本身见 ../waypoints.py)
+ plan.py: Waypoints -> 按时间参数化的参考轨迹 Plan;
+ tracker.py: 跟踪器的接口 Tracker (每一步: Plan -> 车辆的位姿与速度);
+ ideal.py / bicycle.py: 两种跟踪器, VehicleConfig.tracker 从 TRACKERS 中选择.
LastEditTime: 2026-11-07
"""

from tshub.sim.vehicle.actions.tracking.bicycle import BicycleParams, BicycleTracker
from tshub.sim.vehicle.actions.tracking.ideal import IdealTracker
from tshub.sim.vehicle.actions.tracking.plan import Plan, Pose
from tshub.sim.vehicle.actions.tracking.tracker import Tracker

__all__ = ["BicycleParams", "BicycleTracker", "IdealTracker", "Plan", "Pose", "TRACKERS", "Tracker"]

TRACKERS: dict[str, type[Tracker]] = {
    "ideal": IdealTracker,
    "bicycle": BicycleTracker,
}
