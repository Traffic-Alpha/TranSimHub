"""
@Author: WANG Maonan
@Date: 2026-06-01 00:00:00
@Description: 飞行器动力学, AircraftConfig.dynamics 从 DYNAMICS 中选择
+ 'multirotor' (默认): 多旋翼, 偏航独立, 倾斜机身产生水平加速度, 有惯性 / 风 / 姿态;
+ 'kinematic': 理想飞行器, 速度和偏航瞬间到达设定值, 没有姿态.
参数分别见 MultirotorParams / KinematicParams, 通过 AircraftConfig.dynamics_params 修改.
LastEditTime: 2026-11-06
"""

from typing import Any

from tshub.sim.aircraft.dynamics.base import AircraftDynamics, Body, Setpoint
from tshub.sim.aircraft.dynamics.energy import EnergyParams, propulsion_power
from tshub.sim.aircraft.dynamics.kinematic import KinematicDynamics, KinematicParams
from tshub.sim.aircraft.dynamics.multirotor import MultirotorDynamics, MultirotorParams

__all__ = [
    "AircraftDynamics",
    "Body",
    "DYNAMICS",
    "EnergyParams",
    "KinematicDynamics",
    "KinematicParams",
    "MultirotorDynamics",
    "MultirotorParams",
    "Setpoint",
    "create_dynamics",
    "propulsion_power",
]

DYNAMICS = {
    "multirotor": MultirotorDynamics,
    "kinematic": KinematicDynamics,
}


def create_dynamics(
    dynamics_type: str = "multirotor", params: dict[str, Any] | None = None
) -> AircraftDynamics:
    if dynamics_type not in DYNAMICS:
        raise ValueError(f"飞行器动力学只支持 {list(DYNAMICS)}, 现在是 {dynamics_type!r}.")
    return DYNAMICS[dynamics_type](**(params or {}))
