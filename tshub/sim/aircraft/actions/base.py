"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 动作的公共部分: Task 基类, 悬停 (Hold), 飞向目标点的速度
每一条指令在收到时转换为一个 Task, 每个积分步调用 task.setpoint(body, t, h, dynamics) 得到
「世界坐标系的目标速度 + 偏航」(Setpoint), 再交给 dynamics/ 执行. Task 结束 (done = True) 后,
飞行器悬停在终点 (HoldTask, 状态为 'reached').

状态 status:
    'idle'      没有指令, 悬停 (初始状态);
    'executing' 正在执行 (Waypoints / Trajectory / 宏动作, 以及带 duration 的 Velocity);
    'reached'   上一条指令已经完成, 悬停在终点.
Velocity / Compass (没有 duration) 是连续指令 (continuous = True), 没有「完成」的概念, 每一步都可以替换.

飞向目标点的速度 (Waypoints 最后一个点, 宏动作, 悬停):
    v = min(v_cruise, k_pos * d, sqrt(2 * a_brake * d)) * (目标 - 位置) / d
    + k_pos * d: 位置环的 P 控制 (PX4 位置环: vel_sp = Kp * (pos_sp - pos)), 在目标附近线性减速;
    + sqrt(2 * a_brake * d): 匀减速运动 v^2 = 2 * a * d, 保证以 a_brake 能在目标点停下;
    k_pos 与 a_brake 由动力学模型给出 (见 dynamics/base.py).
LastEditTime: 2026-11-07
"""

import math
from collections.abc import Sequence
from dataclasses import dataclass

from tshub.sim.aircraft.dynamics import AircraftDynamics, Body, Setpoint
from tshub.sim.utils.trajectory import ego_to_world

Vector3 = tuple[float, float, float]

FACE_MIN_SPEED = 0.5  # 水平速度低于这个值 (m/s) 时方向不可靠, face_path / face_velocity 保持原来的偏航

_FRAMES = ("world", "body")


def _check_frame(frame: str) -> None:
    if frame not in _FRAMES:
        raise ValueError(f"frame 只支持 {_FRAMES}, 现在是 {frame!r}.")


def _distance(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def goto_velocity(position, target, speed: float, dynamics: AircraftDynamics, h: float) -> list[float]:
    """飞向目标点的速度: v = min(v_cruise, k_pos * d, sqrt(2 * a_brake * d)), 方向指向目标"""
    delta = [target[i] - position[i] for i in range(3)]
    d = math.sqrt(sum(c * c for c in delta))
    if d < 1e-9:
        return [0.0, 0.0, 0.0]
    v = min(speed, dynamics.position_gain(h) * d, math.sqrt(2 * dynamics.braking_accel * d))
    return [c / d * v for c in delta]


def _face(velocity: Sequence[float], fallback: float) -> float:
    """机头朝向水平速度方向; 水平速度很小时返回 fallback"""
    if math.hypot(velocity[0], velocity[1]) < FACE_MIN_SPEED:
        return fallback
    return math.atan2(velocity[1], velocity[0])


def _body_to_world(point: Sequence[float], origin: Sequence[float], yaw: float) -> Vector3:
    """机体坐标系 (x 前, y 左, z 上, 只随 yaw 旋转) 的点 -> 世界坐标系, 水平方向见 utils.trajectory.ego_to_world"""
    x, y = ego_to_world(point[:2], origin[:2], yaw)
    return (x, y, origin[2] + point[2])


class Task:
    name = "Task"
    continuous = False  # 连续指令: 每一步都可以被替换, 没有「完成」

    def __init__(self, body: Body) -> None:
        self.status = "executing"
        self.done = False
        self.yaw0 = body.yaw  # 收到指令时的偏航角
        self.goal: Vector3 | None = None  # 完成后悬停的位置; None 表示悬停在完成时的位置
        self.goal_yaw: float | None = None

    def setpoint(self, body: Body, t: float, h: float, dynamics: AircraftDynamics) -> Setpoint:
        raise NotImplementedError

    def check_done(self, body: Body, t: float) -> bool:
        """动力学推进一步后检查任务是否已经完成"""
        return self.done

    def distance_to_goal(self, body: Body) -> float | None:
        """到终点的剩余距离 (m), 没有终点的指令为 None"""
        return None


class HoldTask(Task):
    """在 position 悬停, 偏航保持 yaw"""

    name = "Hold"

    def __init__(self, body: Body, position=None, yaw: float | None = None, status: str = "idle") -> None:
        super().__init__(body)
        self.status = status
        self.position = tuple(position) if position is not None else tuple(body.position)
        self.yaw = body.yaw if yaw is None else yaw

    def setpoint(self, body, t, h, dynamics):
        return Setpoint(
            goto_velocity(body.position, self.position, dynamics.max_speed, dynamics, h), yaw=self.yaw
        )

    def distance_to_goal(self, body):
        return _distance(body.position, self.position)  # 到悬停点的距离 (被风吹开时 > 0)


@dataclass
class Hold:
    """在当前位置悬停 (保持当前偏航角)"""
