"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 旋翼无人机的功率模型 (用于统计能耗, 不影响运动)
水平飞行的功率来自 Zeng, Xu & Zhang, "Energy Minimization for Wireless Communication With
Rotary-Wing UAV", IEEE TWC 2019, 是无人机通信 / 协同文献中最常用的模型:

    P(V) = P0 * (1 + 3V^2 / U_tip^2)                                   叶型功率 (blade profile)
         + Pi * sqrt( sqrt(1 + V^4 / (4 v0^4)) - V^2 / (2 v0^2) )       诱导功率 (induced)
         + 0.5 * d0 * rho * s * A * V^3                                 废阻功率 (parasite)

V 为相对空气的水平速度. 悬停 (V = 0) 时 P = P0 + Pi; 默认参数取自该论文的仿真设置, 悬停功率约 168 W.
竖直方向论文没有建模, 这里加上克服重力做功的功率 W * max(vz, 0) (W 为重量, 下降时不回收能量).
LastEditTime: 2026-11-06
"""

import math
from dataclasses import dataclass


@dataclass
class EnergyParams:
    blade_power: float = 79.86  # P0, 悬停时的叶型功率 (W)
    induced_power: float = 88.63  # Pi, 悬停时的诱导功率 (W)
    tip_speed: float = 120.0  # U_tip, 桨尖速度 (m/s)
    induced_velocity: float = 4.03  # v0, 悬停时的平均诱导速度 (m/s)
    fuselage_drag_ratio: float = 0.6  # d0
    air_density: float = 1.225  # rho (kg/m^3)
    rotor_solidity: float = 0.05  # s
    rotor_area: float = 0.503  # A (m^2)
    weight: float = 20.0  # W, 重量 (N)

    def __post_init__(self) -> None:
        for name in ("tip_speed", "induced_velocity"):
            val = getattr(self, name)
            if not math.isfinite(val) or val <= 0:
                raise ValueError(f"EnergyParams.{name} 需要为正有限数, 现在是 {val}.")
        for name in (
            "blade_power",
            "induced_power",
            "fuselage_drag_ratio",
            "air_density",
            "rotor_solidity",
            "rotor_area",
            "weight",
        ):
            val = getattr(self, name)
            if not math.isfinite(val) or val < 0:
                raise ValueError(f"EnergyParams.{name} 需要为非负有限数, 现在是 {val}.")


def propulsion_power(airspeed: float, climb_rate: float, p: EnergyParams) -> float:
    """功率 (W), airspeed 为相对空气的水平速度, climb_rate 为竖直速度 (m/s)"""
    v = abs(airspeed)
    v2 = v * v
    v0_2 = p.induced_velocity**2
    blade = p.blade_power * (1 + 3 * v2 / p.tip_speed**2)
    induced = p.induced_power * math.sqrt(
        max(0.0, math.sqrt(1 + v2 * v2 / (4 * v0_2 * v0_2)) - v2 / (2 * v0_2))
    )
    parasite = 0.5 * p.fuselage_drag_ratio * p.air_density * p.rotor_solidity * p.rotor_area * v**3
    climb = p.weight * max(0.0, climb_rate)
    return blade + induced + parasite + climb
