"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: Plan: 把 Waypoints 转换为世界坐标下、按时间参数化的轨迹 (t_i, p_i), 第一个点是收到指令时车辆的位置.
跟踪器 (tracker.py) 每一步取 t 时刻的参考点 reference(t).
LastEditTime: 2026-11-25
"""

from tshub.sim.utils.trajectory import (
    cumulative_length,
    ego_to_world,
    interpolate_in_time,
    segment_headings,
    wrap_angle,
)
from tshub.sim.vehicle.actions.waypoints import Waypoints

Pose = tuple[float, float, float]  # (x, y, yaw), 车头中心, yaw 为数学角度 (弧度)


class Plan:
    """世界坐标系下、按时间参数化的轨迹 (车头中心)

    times[0] = 收到指令的时刻 t0, points[0] = 那时车辆的位置;
    times[i] = t0 + i * dt, points[i] = waypoints[i - 1] (i >= 1).
    """

    MIN_SEGMENT = 0.2  # m

    def __init__(self, command: Waypoints, start_time: float, pose: Pose) -> None:
        x0, y0, yaw0 = pose
        points, yaws = [(x0, y0)], [yaw0]
        for p in command.points:
            if command.frame == "body":  # 车体坐标 -> 世界坐标, 朝向也加上车头方向
                points.append(ego_to_world(p, (x0, y0), yaw0))
                yaws.append(yaw0 + p[2] if len(p) == 3 else None)
            else:
                points.append((float(p[0]), float(p[1])))
                yaws.append(p[2] if len(p) == 3 else None)
        self.points: list[tuple[float, float]] = points
        self.times: list[float] = [start_time + i * command.dt for i in range(len(points))]
        # 没有给出朝向的点使用轨迹的切线方向; 第一个点保持车辆当前的朝向.
        # 短于 MIN_SEGMENT 的段 (停车, 或者轨迹终点就在车辆附近) 没有可靠的方向, 沿用前一个方向;
        # 否则几厘米的位移会给出任意的切线, 跟踪器会朝这个方向打方向
        tangent = segment_headings(points, default=yaw0, min_length=self.MIN_SEGMENT)
        tangent[0] = yaw0
        self.yaws: list[float] = [wrap_angle(y if y is not None else t) for y, t in zip(yaws, tangent)]
        self.cum_s = cumulative_length(points)

    @property
    def end_time(self) -> float:
        return self.times[-1]

    def reference(self, t: float) -> tuple[tuple[float, float], float, float]:
        """t 时刻轨迹上的参考点: (位置, 朝向, 速度)"""
        return interpolate_in_time(self.times, self.points, t, self.yaws)

    def remaining(self, t: float) -> int:
        """还没有到达时刻的 waypoint 个数 (不含起点)"""
        return sum(1 for ti in self.times[1:] if ti > t + 1e-9)
