"""
@Author: WANG Maonan
@Date: 2023-08-23 15:18:54
@Description: 车辆: 状态观测与控制
+ state.py: 一辆车的状态 VehicleState;
+ actions/: 动作, 每种一个文件. 行为级动作 (变道 / 速度, 由 SUMO 执行) 与轨迹级动作 (Waypoints); Release 见 tshub.sim;
+ module.py: 对接环境 (VehicleModule).
LastEditTime: 2026-11-25
"""

from tshub.sim.config import Spawn, VehicleConfig
from tshub.sim.vehicle.actions import TRACKERS, BicycleParams, Waypoints
from tshub.sim.vehicle.module import VehicleModule
from tshub.sim.vehicle.state import VehicleState

__all__ = [
    "BicycleParams",
    "Spawn",
    "TRACKERS",
    "VehicleConfig",
    "VehicleModule",
    "VehicleState",
    "Waypoints",
]
