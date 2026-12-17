"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 按时间跟踪 Trajectory: 收到指令后第 t 秒应该位于 (x, y, z), 多架飞行器可以按时间同步
v = v_ref(t) + k_pos * (p_ref(t) - p), 即「速度前馈 + 位置反馈」(PX4 位置环的形式).
LastEditTime: 2026-11-07
"""

import bisect
import math
from collections.abc import Sequence
from dataclasses import dataclass

from tshub.sim.aircraft.actions.base import (
    Body,
    Setpoint,
    Task,
    Vector3,
    _body_to_world,
    _check_frame,
    _distance,
    _face,
    goto_velocity,
)
from tshub.sim.utils.trajectory import wrap_angle


@dataclass
class Trajectory:
    """按时间跟踪轨迹: 收到指令后第 t 秒应该位于 (x, y, z)

    与 Waypoints 的区别是规定了到达每个点的时间, 适合多机协同 (同时到达) 与 VLA 输出的 action chunk.
    两点之间线性插值, 参考速度为这一段的平均速度; 结束后悬停在最后一个点.

    Args:
        points: [(t, x, y, z)] 或 [(t, x, y, z, yaw)], t 从 0 开始递增 (相对于收到指令的时刻).
            t > 0 的第一个点之前, 从当前位置出发.
        acceptance_radius: 时间结束并且与最后一个点的距离小于这个值时认为到达 (m);
            时间结束但还没有到达时 (轨迹太激进, 动力学跟不上), 继续飞向最后一个点.
        face_path: 同 Waypoints.
    """

    points: Sequence[tuple[float, ...]]
    acceptance_radius: float = 1.0
    frame: str = "world"
    face_path: bool = True

    def __post_init__(self) -> None:
        _check_frame(self.frame)
        if not math.isfinite(self.acceptance_radius) or self.acceptance_radius <= 0:
            raise ValueError(f"Trajectory.acceptance_radius 需要为正有限数, 现在是 {self.acceptance_radius}.")
        if len(self.points) == 0:
            raise ValueError("Trajectory 至少需要一个点.")
        if any(len(p) not in (4, 5) for p in self.points):
            raise ValueError("Trajectory 的每个点需要是 (t, x, y, z) 或 (t, x, y, z, yaw).")
        times = [p[0] for p in self.points]
        if (
            not all(math.isfinite(x) for point in self.points for x in point)
            or times[0] < 0
            or any(b <= a for a, b in zip(times, times[1:]))
        ):
            raise ValueError("Trajectory 的坐标、偏航和时间需要有限, 时间非负且严格递增.")


class TrajectoryTask(Task):
    """按时间跟踪: v = v_ref(t) + k_pos * (p_ref(t) - p)"""

    name = "Trajectory"

    def __init__(self, body: Body, command: Trajectory, t: float) -> None:
        super().__init__(body)
        self.command = command
        origin, yaw0 = tuple(body.position), body.yaw
        times, points, yaws = [], [], []
        if command.points[0][0] > 1e-9:  # 第一个点不在 t = 0 时, 从当前位置出发
            times.append(t)
            points.append(origin)
            yaws.append(yaw0 if len(command.points[0]) == 5 else None)
        for p in command.points:
            times.append(t + p[0])
            points.append(
                _body_to_world(p[1:4], origin, yaw0) if command.frame == "body" else tuple(map(float, p[1:4]))
            )
            yaws.append(
                None
                if len(p) == 4
                else (wrap_angle(yaw0 + p[4]) if command.frame == "body" else wrap_angle(float(p[4])))
            )
        self.times, self.points, self.yaws = times, points, yaws
        self.hold_yaw = yaw0
        self.goal = points[-1]

    def reference(self, t: float) -> tuple[Vector3, Vector3, float | None]:
        """t 时刻的参考位置, 参考速度 (这一段的平均速度) 与参考偏航 (两端都给出时线性插值)"""
        times, points = self.times, self.points
        if len(times) == 1 or t >= times[-1]:
            return points[-1], (0.0, 0.0, 0.0), self.yaws[-1]
        i = max(0, min(bisect.bisect_right(times, t) - 1, len(times) - 2))
        dt = times[i + 1] - times[i]
        ratio = max(0.0, min(1.0, (t - times[i]) / dt))
        # 位置线性插值 p = p_i + ratio * (p_{i+1} - p_i), 速度 = (p_{i+1} - p_i) / dt
        a, b = points[i], points[i + 1]
        position = tuple(a[k] + ratio * (b[k] - a[k]) for k in range(3))
        velocity = tuple((b[k] - a[k]) / dt for k in range(3))
        ya, yb = self.yaws[i], self.yaws[i + 1]
        if ya is not None and yb is not None:
            yaw = wrap_angle(ya + ratio * wrap_angle(yb - ya))
        elif yb is not None:
            yaw = yb
        else:
            yaw = ya
        return position, velocity, yaw

    def check_done(self, body, t):
        if (
            t >= self.times[-1] - 1e-9
            and _distance(body.position, self.points[-1]) < self.command.acceptance_radius
        ):
            if self.yaws[-1] is not None:
                self.hold_yaw = self.yaws[-1]
                self.goal_yaw = self.hold_yaw
            return True
        return False

    def setpoint(self, body, t, h, dynamics):
        if self.check_done(body, t):
            self.done = True
        position, v_ref, yaw = self.reference(t)
        at_end = len(self.times) == 1 or t >= self.times[-1]
        if at_end:
            velocity = goto_velocity(body.position, position, dynamics.max_speed, dynamics, h)
        else:
            k = dynamics.position_gain(h)
            velocity = [v_ref[i] + k * (position[i] - body.position[i]) for i in range(3)]
        if yaw is not None:
            self.hold_yaw = yaw
        elif self.command.face_path:
            self.hold_yaw = _face(velocity if at_end else v_ref, self.hold_yaw)
        self.goal_yaw = self.hold_yaw
        return Setpoint(velocity, yaw=self.hold_yaw)

    def distance_to_goal(self, body):
        return _distance(body.position, self.points[-1])
