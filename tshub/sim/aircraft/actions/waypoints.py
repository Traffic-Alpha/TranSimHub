"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 轨迹 Waypoints: 依次飞过每个点 (规划 / 多机协同 / VLA action chunk), 参考 AirSim moveOnPath
中间点以巡航速度飞过, 最后一个点减速停下 (见 base.goto_velocity), 到达后悬停在终点.
LastEditTime: 2026-11-07
"""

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


def _point_to_segment_distance(point: Sequence[float], a: Sequence[float], b: Sequence[float]) -> float:
    """点到三维线段 [a, b] 的最短距离 (用于防止高速经过中间航点时因离散采样越过导致振荡)"""
    ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    ab_sq = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]
    if ab_sq < 1e-18:
        return _distance(point, a)
    t = ((point[0] - a[0]) * ab[0] + (point[1] - a[1]) * ab[1] + (point[2] - a[2]) * ab[2]) / ab_sq
    t = max(0.0, min(1.0, t))
    closest = (a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2])
    return _distance(point, closest)


@dataclass
class Waypoints:
    """依次飞过每个点, 最后悬停在最后一个点

    Args:
        points: [(x, y, z)] 或 [(x, y, z, yaw)]; frame='body' 时相对于收到指令时的机体 (yaw 也是相对的).
        speed: 巡航速度 (m/s), 接近最后一个点时减速.
        acceptance_radius: 与中间点的距离小于这个值时切换到下一个点; 与最后一个点的距离小于这个值时认为到达 (m).
        face_path: 没有给出 yaw 的点, 机头朝向飞行方向; False 时保持收到指令时的偏航角.
    """

    points: Sequence[tuple[float, ...]]
    speed: float = 5.0
    acceptance_radius: float = 1.0
    frame: str = "world"
    face_path: bool = True

    def __post_init__(self) -> None:
        _check_frame(self.frame)
        if len(self.points) == 0:
            raise ValueError("Waypoints 至少需要一个点.")
        if any(len(p) not in (3, 4) for p in self.points):
            raise ValueError("Waypoints 的每个点需要是 (x, y, z) 或 (x, y, z, yaw).")
        if (
            not math.isfinite(self.speed)
            or self.speed <= 0
            or not math.isfinite(self.acceptance_radius)
            or self.acceptance_radius <= 0
        ):
            raise ValueError("Waypoints.speed 与 acceptance_radius 需要为正有限数.")


class WaypointsTask(Task):
    """依次飞向每个点: 中间点以巡航速度飞过 (距离小于 acceptance_radius 时切换), 最后一个点减速停下"""

    name = "Waypoints"

    def __init__(self, body: Body, command: Waypoints) -> None:
        super().__init__(body)
        self.command = command
        origin, yaw0 = tuple(body.position), body.yaw
        self.points: list[Vector3] = []
        self.yaws: list[float | None] = []
        for p in command.points:
            if command.frame == "body":
                self.points.append(_body_to_world(p, origin, yaw0))
                self.yaws.append(wrap_angle(yaw0 + p[3]) if len(p) == 4 else None)
            else:
                self.points.append((float(p[0]), float(p[1]), float(p[2])))
                self.yaws.append(p[3] if len(p) == 4 else None)
        self.index = 0
        self.hold_yaw = yaw0
        self.goal = self.points[-1]
        self._prev_position: Vector3 = origin

    def _advance_waypoints(self, body: Body) -> None:
        c, last = self.command, len(self.points) - 1
        # 到达中间点后切换到下一个点 (用线段距离防止高速单步越过中间点)
        while (
            self.index < last
            and _point_to_segment_distance(self.points[self.index], self._prev_position, body.position)
            < c.acceptance_radius
        ):
            self.index += 1
        self._prev_position = tuple(body.position)

    def check_done(self, body, t):
        self._advance_waypoints(body)
        if (
            self.index == len(self.points) - 1
            and _distance(body.position, self.points[-1]) < self.command.acceptance_radius
        ):
            if self.yaws[-1] is not None:
                self.hold_yaw = self.yaws[-1]
                self.goal_yaw = self.hold_yaw
            return True
        return False

    def setpoint(self, body, t, h, dynamics):
        c, last = self.command, len(self.points) - 1
        self._advance_waypoints(body)
        target = self.points[self.index]
        if self.index == last:
            if _distance(body.position, target) < c.acceptance_radius:
                self.done = True
            velocity = goto_velocity(body.position, target, c.speed, dynamics, h)
        else:  # 中间点不减速: 以巡航速度朝向它
            d = _distance(body.position, target)
            velocity = [(target[i] - body.position[i]) / d * c.speed for i in range(3)]
        # 偏航: 点上给出的 yaw > 朝向飞行方向 > 保持收到指令时的偏航
        if self.yaws[self.index] is not None:
            self.hold_yaw = self.yaws[self.index]
        elif c.face_path:
            self.hold_yaw = _face(velocity, self.hold_yaw)
        self.goal_yaw = self.hold_yaw
        return Setpoint(velocity, yaw=self.hold_yaw)

    def distance_to_goal(self, body):
        """到当前目标点的距离 + 之后各段的长度"""
        d = _distance(body.position, self.points[self.index])
        return d + sum(
            _distance(a, b) for a, b in zip(self.points[self.index :], self.points[self.index + 1 :])
        )
