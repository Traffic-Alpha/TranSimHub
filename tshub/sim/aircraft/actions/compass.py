"""
@Author: WANG Maonan
@Date: 2023-08-29 17:58:42
@Description: 离散动作 Compass(speed, index): 从方向表中选一个单位方向 d, 目标速度 v = speed * d (世界坐标系)
AircraftConfig.action_type 选择方向表 (ACTION_TYPES), 离散动作空间的大小 = len(directions(action_type)).
执行时转换为 Velocity(face_velocity=True), 机头朝向飞行方向.
LastEditTime: 2026-11-07
"""

import math
import numbers
from dataclasses import dataclass

from tshub.sim.aircraft.actions.base import Task
from tshub.sim.aircraft.actions.velocity import Velocity, VelocityTask


@dataclass
class Compass:
    """离散动作: (speed, index) 按 AircraftConfig.action_type 的方向表 (下面的 ACTION_TYPES) 映射为
    世界坐标系的速度 v = speed * 第 index 个单位方向, 机头朝向速度方向.

    方向表 (action_type):
    + stationary: 只有一个方向 (0, 0, 0), 保持悬停;
    + horizontal_movement: 8 个水平方向, index = k 时方位角为 45k° (0 为 +x, 逆时针), 高度不变;
    + vertical_movement: index 0 悬停 / 1 上升 / 2 下降, 水平位置不变;
    + combined_movement: 8 个方位角 × 5 个俯仰角 (-90, -45, 0, 45, 90°) = 40 个方向,
      index = azimuth_index * 5 + elevation_index (例如 index 2 是方位角 0°、水平飞行).
    """

    speed: float
    index: int

    def __post_init__(self) -> None:
        if not math.isfinite(self.speed) or self.speed < 0:
            raise ValueError(f"Compass.speed 需要为非负有限数, 现在是 {self.speed}.")
        if isinstance(self.index, bool) or not isinstance(self.index, numbers.Integral):
            raise TypeError(f"Compass.index 需要是整数, 现在是 {self.index!r}.")
        self.index = int(self.index)


Vector = tuple[float, float, float]


def _direction(azimuth_deg: float, elevation_deg: float = 0.0) -> Vector:
    """球坐标 -> 直角坐标的单位向量 (半径为 1):
        x = cos(el) * cos(az), y = cos(el) * sin(az), z = sin(el)
    el = ±90° 时为竖直上升 / 下降, 此时方位角不起作用
    """
    az, el = math.radians(azimuth_deg), math.radians(elevation_deg)
    return (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))


_AZIMUTHS = (0, 45, 90, 135, 180, 225, 270, 315)
_ELEVATIONS = (-90, -45, 0, 45, 90)

ACTION_TYPES = {
    "stationary": ((0.0, 0.0, 0.0),),
    "horizontal_movement": tuple(_direction(az) for az in _AZIMUTHS),
    "vertical_movement": ((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.0, -1.0)),
    # 外层是方位角, 内层是俯仰角, 所以 index = azimuth_index * len(_ELEVATIONS) + elevation_index
    "combined_movement": tuple(_direction(az, el) for az in _AZIMUTHS for el in _ELEVATIONS),
}


def directions(action_type: str) -> list[Vector]:
    """action_type 的方向表, 离散动作空间的大小 = len(directions(action_type))"""
    if action_type not in ACTION_TYPES:
        raise ValueError(f"飞行器离散动作只支持 {list(ACTION_TYPES)}, 现在是 {action_type}.")
    return list(ACTION_TYPES[action_type])


def compass_velocity(action_type: str, speed: float, index: int) -> Vector:
    """(speed, index) -> 目标速度 (vx, vy, vz) = speed * 第 index 个单位方向"""
    table = directions(action_type)
    if not 0 <= index < len(table):
        raise ValueError(f"{action_type} 的 index 需要在 [0, {len(table)}) 中, 现在是 {index}.")
    dx, dy, dz = table[index]
    return (speed * dx, speed * dy, speed * dz)


def compass_task(command: Compass, body, t: float, action_type: str) -> Task:
    """Compass -> 世界坐标系的 Velocity, 机头朝向速度方向"""
    vx, vy, vz = compass_velocity(action_type, command.speed, int(command.index))
    task = VelocityTask(body, Velocity(vx, vy, vz, face_velocity=True), t)
    task.name = "Compass"
    return task
