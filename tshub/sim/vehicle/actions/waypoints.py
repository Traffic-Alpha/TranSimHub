"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: Waypoints 指令: 规划器输出的一串未来位置 (自动驾驶中常见的输出形式, 例如每 0.5 s 一个点)
新的 Waypoints 会替换旧的; 没有新指令时继续跟踪旧的轨迹, 轨迹走完后减速停车.
执行见 tracking/ (Plan 与跟踪器), 由 VehicleConfig.tracker 选择跟踪器.
例子: actions['vehicle'] = {'cav_0': Waypoints([(x1, y1), (x2, y2), ...], dt=0.5)}
与飞行器的 Waypoints (tshub.sim.aircraft.actions.Waypoints) 的区别: 车辆的点是二维的, 按时间 (dt) 到达, 由跟踪器执行;
飞行器的点是三维的, 按巡航速度 (speed) 依次飞过. 两者的 frame 含义相同: 'world' 世界坐标 / 'body' 收到指令时的机体坐标.
LastEditTime: 2026-11-25
"""

import math
from collections.abc import Sequence
from dataclasses import dataclass


@dataclass
class Waypoints:
    """一串未来的目标位置, 第 i 个点 (从 0 开始) 是 (i + 1) * dt 秒之后车辆应该到达的位置.

    Args:
        points: [(x, y)] 或 [(x, y, yaw)], 参考点是车头中心 (与 obs['vehicle'][id]['position'] 一致).
            yaw 为数学角度 (弧度, +x 为 0, 逆时针), 只有 ideal 跟踪器使用; 不给出时由轨迹的切线方向得到.
        dt (float): 相邻两个点之间的时间间隔 (秒), 决定了期望速度.
        frame (str): 'world' 世界坐标; 'body' 收到指令时的车体坐标系 (原点为车头中心, x 向前, y 向左),
            此时 yaw 也是相对于车头方向的角度.
    """

    points: Sequence[tuple[float, ...]]
    dt: float = 0.5
    frame: str = "world"

    def __post_init__(self) -> None:
        if len(self.points) == 0:
            raise ValueError("Waypoints 至少需要一个点.")
        if any(len(p) not in (2, 3) for p in self.points):
            raise ValueError("Waypoints 的每个点需要是 (x, y) 或 (x, y, yaw).")
        if any(not math.isfinite(float(c)) for p in self.points for c in p):
            raise ValueError("Waypoints 的坐标和朝向需要都是有限数.")
        if not math.isfinite(self.dt) or self.dt <= 0:
            raise ValueError(f"Waypoints.dt 需要是大于 0 的有限数, 现在是 {self.dt}.")
        if self.frame not in ("world", "body"):
            raise ValueError(f"Waypoints.frame 只支持 'world' / 'body', 现在是 {self.frame}.")
