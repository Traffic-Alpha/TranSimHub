"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 连续控制 Velocity: 以设定的速度飞行 (RL / VLA 直接输出速度), 参考 AirSim moveByVelocity
没有 duration 时是连续指令: 没有「完成」, 每一步都可以替换; control 只是把速度 (body 系时旋转到世界坐标系) 和偏航转发给 dynamics.
LastEditTime: 2026-11-07
"""

import math
from dataclasses import dataclass

from tshub.sim.aircraft.actions.base import Body, Setpoint, Task, _check_frame, _face


@dataclass
class Velocity:
    """以设定的速度飞行, 直到被新的指令替换 (或经过 duration 秒后悬停)

    Args:
        vx, vy, vz: 目标速度 (m/s). frame='body' 时 vx 向前, vy 向左 (随飞行器转动), vz 向上.
        frame: 'world' 或 'body'.
        yaw_rate: 偏航角速度 (rad/s, 逆时针为正); 给出时优先使用.
        yaw: 目标偏航角 (rad, 世界坐标系).
        face_velocity: 机头朝向水平速度的方向 (水平速度很小时保持).
            三者都没有给出时保持当前的偏航角.
        duration: 持续时间 (s); None 表示一直执行到下一条指令.
    """

    vx: float
    vy: float
    vz: float = 0.0
    frame: str = "world"
    yaw_rate: float | None = None
    yaw: float | None = None
    face_velocity: bool = False
    duration: float | None = None

    def __post_init__(self) -> None:
        _check_frame(self.frame)
        if self.frame == "body" and self.face_velocity:
            raise ValueError("Velocity 不支持 frame='body' 与 face_velocity=True 同时使用.")
        if self.duration is not None and (not math.isfinite(self.duration) or self.duration <= 0):
            raise ValueError(f"Velocity.duration 需要为正有限数, 现在是 {self.duration}.")


class VelocityTask(Task):
    name = "Velocity"

    def __init__(self, body: Body, command: Velocity, t: float) -> None:
        super().__init__(body)
        self.command = command
        self.end_time = None if command.duration is None else t + command.duration
        self.continuous = command.duration is None
        self.hold_yaw = body.yaw  # 没有给出偏航时保持的角度

    def check_done(self, body, t):
        return self.end_time is not None and t >= self.end_time - 1e-9

    def setpoint(self, body, t, h, dynamics):
        c = self.command
        if self.check_done(body, t):
            self.done = True
        if c.frame == "body":  # 机体速度随当前的偏航旋转: (vx, vy) -> (vx*cos - vy*sin, vx*sin + vy*cos)
            cos_yaw, sin_yaw = math.cos(body.yaw), math.sin(body.yaw)
            velocity = [c.vx * cos_yaw - c.vy * sin_yaw, c.vx * sin_yaw + c.vy * cos_yaw, c.vz]
        else:
            velocity = [c.vx, c.vy, c.vz]
        if c.yaw_rate is not None:
            return Setpoint(velocity, yaw_rate=c.yaw_rate)
        if c.yaw is not None:
            return Setpoint(velocity, yaw=c.yaw)
        if c.face_velocity:
            self.hold_yaw = _face(velocity, self.hold_yaw)
        return Setpoint(velocity, yaw=self.hold_yaw)
