"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 宏动作 (VLN, 参考 AerialVLN / OpenFly / CityNav): Forward(m) / Turn(rad) / Ascend(m) / Descend(m) / Stop()
以收到指令时的机体为参考: 收到时算好目标点 (或目标角度), 到达后悬停.
角度与 tshub 的其他接口一样用弧度, 例如 VLN 中常见的「左转 15 度」为 Turn(math.radians(15)).
LastEditTime: 2026-11-25
"""

import math
from dataclasses import dataclass

from tshub.sim.aircraft.actions.base import Body, HoldTask, Setpoint, Task, Vector3, _distance, goto_velocity
from tshub.sim.utils.trajectory import wrap_angle

MACRO_ACCEPTANCE = 0.3  # 宏动作 (Forward / Ascend / Descend) 到达目标点的距离 (m)
TURN_ACCEPTANCE = math.radians(1.0)  # Turn 完成的角度误差 (rad)


@dataclass
class Forward:
    """沿机头方向水平前进 distance 米 (负数为后退)"""

    distance: float
    speed: float = 3.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.distance):
            raise ValueError(f"Forward.distance 需要为有限数, 现在是 {self.distance}.")
        if not math.isfinite(self.speed) or self.speed <= 0:
            raise ValueError(f"Forward.speed 需要为正有限数, 现在是 {self.speed}.")


@dataclass
class Turn:
    """原地转向 angle 弧度, 正数向左 (逆时针); 可以超过半圈 (例如 Turn(2 * math.pi) 转一整圈)"""

    angle: float

    def __post_init__(self) -> None:
        if not math.isfinite(self.angle):
            raise ValueError(f"Turn.angle 需要为有限数, 现在是 {self.angle}.")


@dataclass
class Ascend:
    """上升 distance 米"""

    distance: float
    speed: float = 2.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.distance):
            raise ValueError(f"Ascend.distance 需要为有限数, 现在是 {self.distance}.")
        if not math.isfinite(self.speed) or self.speed <= 0:
            raise ValueError(f"Ascend.speed 需要为正有限数, 现在是 {self.speed}.")


@dataclass
class Descend:
    """下降 distance 米"""

    distance: float
    speed: float = 2.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.distance):
            raise ValueError(f"Descend.distance 需要为有限数, 现在是 {self.distance}.")
        if not math.isfinite(self.speed) or self.speed <= 0:
            raise ValueError(f"Descend.speed 需要为正有限数, 现在是 {self.speed}.")


@dataclass
class Stop:
    """结束 (VLN 的 STOP 动作): 原地悬停, 立即 reached"""


class GoToTask(Task):
    """宏动作 Forward / Ascend / Descend: 飞到收到指令时计算好的目标点, 偏航保持不变"""

    def __init__(self, body: Body, name: str, target: Vector3, speed: float) -> None:
        super().__init__(body)
        self.name = name
        self.target, self.speed = target, speed
        self.goal, self.goal_yaw = target, body.yaw

    def check_done(self, body, t):
        return _distance(body.position, self.target) < MACRO_ACCEPTANCE

    def setpoint(self, body, t, h, dynamics):
        if self.check_done(body, t):
            self.done = True
        return Setpoint(goto_velocity(body.position, self.target, self.speed, dynamics, h), yaw=self.goal_yaw)

    def distance_to_goal(self, body):
        return _distance(body.position, self.target)


class TurnTask(Task):
    """原地转向: 记录已经转过的角度 (不取模), 所以可以转超过 180 度"""

    name = "Turn"

    def __init__(self, body: Body, command: Turn) -> None:
        super().__init__(body)
        self.position = tuple(body.position)
        self.remaining = float(command.angle)  # 还需要转的角度 (rad), 逆时针为正
        self.last_yaw = body.yaw
        self.goal = self.position
        self.goal_yaw = wrap_angle(body.yaw + self.remaining)

    def _update_remaining(self, body: Body) -> None:
        self.remaining -= wrap_angle(body.yaw - self.last_yaw)  # 减去上一个积分步转过的角度
        self.last_yaw = body.yaw

    def check_done(self, body, t):
        self._update_remaining(body)
        return abs(self.remaining) < TURN_ACCEPTANCE

    def setpoint(self, body, t, h, dynamics):
        if self.check_done(body, t):
            self.done = True
        velocity = goto_velocity(body.position, self.position, dynamics.max_speed, dynamics, h)
        yaw_rate = max(-dynamics.max_yaw_rate, min(dynamics.max_yaw_rate, self.remaining / h))
        return Setpoint(velocity, yaw_rate=yaw_rate)

    def distance_to_goal(self, body):
        return _distance(body.position, self.position)


def macro_task(command, body, min_altitude: float = 0.0) -> Task:
    """宏动作 -> Task, 目标点在收到指令时计算"""
    x, y, z = body.position
    if isinstance(command, Forward):  # 沿机头方向水平前进: 目标 = p + d * (cos(yaw), sin(yaw), 0)
        target = (x + command.distance * math.cos(body.yaw), y + command.distance * math.sin(body.yaw), z)
        return GoToTask(body, "Forward", target, command.speed)
    if isinstance(command, Ascend):
        return GoToTask(body, "Ascend", (x, y, z + abs(command.distance)), command.speed)
    if isinstance(command, Descend):
        target_z = max(min_altitude, z - abs(command.distance))
        return GoToTask(body, "Descend", (x, y, target_z), command.speed)
    if isinstance(command, Turn):
        return TurnTask(body, command)
    task = HoldTask(body, status="reached")  # Stop: 原地悬停, 立即完成
    task.name = "Stop"
    return task


MACROS = (Forward, Turn, Ascend, Descend, Stop)
