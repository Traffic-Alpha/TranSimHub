"""
@Author: WANG Maonan
@Date: 2026-06-01 00:00:00
@Description: 运动学模型 (理想飞行器, 没有惯性)
速度和偏航角瞬间等于设定值 (仍然受最大速度限制), 位置按速度积分:
    v_{k+1} = limit(v_sp),   p_{k+1} = p_k + v_{k+1} * h      (欧拉积分)
姿态 (roll / pitch) 始终为 0. 适合只关心「飞到哪里」的任务 (覆盖, 任务分配), 或者用来验证上层的规划.
位置环增益取 1/h: 飞向目标点时 v = 距离 / h, 最后一个积分步恰好到达目标点 (不会来回振荡).
LastEditTime: 2026-11-06
"""

import math
from dataclasses import dataclass

from tshub.sim.aircraft.dynamics.base import AircraftDynamics, Body, Setpoint
from tshub.sim.utils.trajectory import wrap_angle


@dataclass
class KinematicParams:
    max_speed: float = 15.0  # 最大水平速度 (m/s)
    max_climb_rate: float = 5.0  # 最大上升速度 (m/s)
    max_descent_rate: float = 5.0  # 最大下降速度 (m/s)
    max_yaw_rate: float = 3.14  # 只在给出偏航角速度时使用 (rad/s)
    min_altitude: float = 0.0
    substep: float = 0.02  # 积分步长 (s)

    def __post_init__(self) -> None:
        for name in ("max_speed", "max_climb_rate", "max_descent_rate", "max_yaw_rate", "substep"):
            val = getattr(self, name)
            if not math.isfinite(val) or val <= 0:
                raise ValueError(f"KinematicParams.{name} 需要为正有限数, 现在是 {val}.")
        if not math.isfinite(self.min_altitude):
            raise ValueError(f"KinematicParams.min_altitude 需要为有限数, 现在是 {self.min_altitude}.")


class KinematicDynamics(AircraftDynamics):
    def __init__(self, **params) -> None:
        self.p = KinematicParams(**params)
        super().__init__(
            self.p.max_speed,
            self.p.max_climb_rate,
            self.p.max_descent_rate,
            self.p.max_yaw_rate,
            self.p.min_altitude,
        )
        self.substep = self.p.substep

    def position_gain(self, h: float) -> float:
        return 1.0 / h

    @property
    def braking_accel(self) -> float:
        return float("inf")  # 可以瞬间停下

    def step(self, body: Body, setpoint: Setpoint, h: float) -> None:
        body.velocity = self.limit_velocity(setpoint.velocity)
        body.position = [body.position[i] + body.velocity[i] * h for i in range(3)]
        # 偏航: 给出角度时直接转到这个角度, 给出角速度时按角速度积分
        old_yaw = body.yaw
        if setpoint.yaw_rate is not None:
            body.yaw = wrap_angle(
                body.yaw + max(-self.max_yaw_rate, min(self.max_yaw_rate, setpoint.yaw_rate)) * h
            )
        elif setpoint.yaw is not None:
            body.yaw = wrap_angle(setpoint.yaw)
        body.yaw_rate = wrap_angle(body.yaw - old_yaw) / h
        body.roll = body.pitch = 0.0
        self.ground(body)
