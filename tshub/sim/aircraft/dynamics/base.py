"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 飞行器动力学的接口
+ Body: 动力学状态 (位置, 速度, 偏航, 姿态), 由动力学模型原地更新;
+ Setpoint: 动作的 Task (actions/) 每个积分步给出的设定值: 世界坐标系的目标速度 + 目标偏航角或偏航角速度;
+ AircraftDynamics: (Body, Setpoint, h) -> 更新后的 Body.
指令 -> 设定值的转换 (例如飞向某个点时的速度) 在 actions/ 中完成, 与具体的模型无关;
模型只需要告诉控制层两个量: 位置环的增益 position_gain 与可以用来刹车的水平加速度 braking_accel.
LastEditTime: 2026-11-07
"""

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field

from tshub.sim.utils.trajectory import wrap_angle


@dataclass
class Body:
    position: list[float]  # (x, y, z), m
    velocity: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])  # m/s
    yaw: float = 0.0  # rad, +x 为 0, 逆时针为正
    yaw_rate: float = 0.0  # rad/s
    roll: float = 0.0  # rad, 正值左侧抬起 (向右倾斜)
    pitch: float = 0.0  # rad, 正值抬头


@dataclass
class Setpoint:
    velocity: list[float]  # 世界坐标系的目标速度 (m/s)
    yaw: float | None = None  # 目标偏航角 (rad)
    yaw_rate: float | None = None  # 目标偏航角速度 (rad/s), 给出时优先于 yaw; 两者都没有时偏航角不变


class AircraftDynamics(ABC):
    def __init__(
        self,
        max_speed: float,
        max_climb_rate: float,
        max_descent_rate: float,
        max_yaw_rate: float,
        min_altitude: float,
    ) -> None:
        self.max_speed = max_speed  # 最大水平速度 (m/s)
        self.max_climb_rate = max_climb_rate  # 最大上升速度 (m/s)
        self.max_descent_rate = max_descent_rate  # 最大下降速度 (m/s)
        self.max_yaw_rate = max_yaw_rate  # 最大偏航角速度 (rad/s)
        self.min_altitude = min_altitude  # 最低高度 (m), 一般为地面 0

    # -- 控制层使用的两个量 --
    @abstractmethod
    def position_gain(self, h: float) -> float:
        """位置环增益 k (1/s): 飞向目标点时 v = k * 距离 (再受巡航速度与刹车距离限制)"""

    @property
    @abstractmethod
    def braking_accel(self) -> float:
        """规划刹车时使用的水平减速度 (m/s^2), 飞向目标点时 v <= sqrt(2 * a * 距离)"""

    @abstractmethod
    def step(self, body: Body, setpoint: Setpoint, h: float) -> None:
        """原地更新 body, 推进 h 秒"""

    def wind_at(self) -> tuple[float, float]:
        """当前的水平风速 (m/s), 默认无风; 能耗按相对空气的速度计算"""
        return (0.0, 0.0)

    # -- 共用的工具 --
    def limit_velocity(self, velocity) -> list[float]:
        """水平速度的模长不超过 max_speed (按比例缩小, 保持方向); 竖直速度限制在 [-max_descent, max_climb]"""
        vx, vy, vz = velocity
        horizontal = math.hypot(vx, vy)
        if horizontal > self.max_speed:
            vx, vy = vx * self.max_speed / horizontal, vy * self.max_speed / horizontal
        return [vx, vy, max(-self.max_descent_rate, min(self.max_climb_rate, vz))]

    def yaw_rate_command(self, body: Body, setpoint: Setpoint, k_yaw: float) -> float:
        """偏航: 给出角速度时直接使用; 给出角度时用 P 控制 r = k_yaw * wrap(yaw_sp - yaw); 都限制在 ±max_yaw_rate"""
        if setpoint.yaw_rate is not None:
            rate = setpoint.yaw_rate
        elif setpoint.yaw is not None:
            rate = k_yaw * wrap_angle(setpoint.yaw - body.yaw)
        else:
            rate = 0.0
        return max(-self.max_yaw_rate, min(self.max_yaw_rate, rate))

    def ground(self, body: Body) -> None:
        """高度不能低于 min_altitude: 到达后停在这个高度, 不再继续下降 (竖直速度不能为负)"""
        if body.position[2] < self.min_altitude:
            body.position[2] = self.min_altitude
            body.velocity[2] = max(0.0, body.velocity[2])
