"""
@Author: WANG Maonan
@Date: 2023-08-23 20:12:21
@Description: 飞行器: 不在 SUMO 中, 由 tshub 积分动力学
文件分层, 依赖只从上往下:
+ actions/:  动作, 每种一个文件 (velocity / compass / waypoints / trajectory / macro): 指令的格式, 以及执行它的 Task,
             每个积分步 Task 输出 setpoint (世界坐标系的目标速度 + 偏航);
+ dynamics/: 机体怎么动, 按 setpoint 更新位置 / 速度 / 姿态 (multirotor / kinematic), 以及能耗 (energy.py);
module.py 把两层组装成一架飞行器 (Aircraft) 并对接环境 (AircraftModule), 输出 state.py 中的 AircraftState.

每一步:
    apply(actions)  指令 -> actions.make_task -> Task (只在收到新指令时)
    advance()       每个积分步 h: setpoint = task.setpoint(...); dynamics.step(body, setpoint, h)
    observe()       Aircraft.state() -> obs['aircraft']
LastEditTime: 2026-11-07
"""

from tshub.sim.aircraft.actions import (
    ACTION_TYPES,
    Ascend,
    Compass,
    Descend,
    Forward,
    Hold,
    Stop,
    Trajectory,
    Turn,
    Velocity,
    Waypoints,
    directions,
)
from tshub.sim.aircraft.dynamics import EnergyParams, KinematicParams, MultirotorParams
from tshub.sim.aircraft.module import Aircraft, AircraftModule, camera_cover_radius
from tshub.sim.aircraft.state import AircraftState
from tshub.sim.config import AircraftConfig

__all__ = [
    "ACTION_TYPES",
    "Aircraft",
    "AircraftConfig",
    "AircraftModule",
    "AircraftState",
    "Ascend",
    "Compass",
    "Descend",
    "EnergyParams",
    "Forward",
    "Hold",
    "KinematicParams",
    "MultirotorParams",
    "Stop",
    "Trajectory",
    "Turn",
    "Velocity",
    "Waypoints",
    "camera_cover_radius",
    "directions",
]
