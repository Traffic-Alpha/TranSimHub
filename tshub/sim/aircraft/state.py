"""
@Author: WANG Maonan
@Date: 2023-08-23 20:13:01
@Description: 一架飞行器的状态, 坐标与 SUMO 一致 (x, y 为路网坐标, z 为高度, 单位 m)
角度约定: yaw 为数学角度 (弧度, +x 为 0, 逆时针为正); pitch 正值抬头, roll 正值左侧抬起.
LastEditTime: 2026-11-25
"""

from dataclasses import dataclass

Vector3 = tuple[float, float, float]


@dataclass
class AircraftState:
    id: str
    aircraft_type: str
    position: Vector3
    velocity: Vector3  # 世界坐标系 (m/s)
    speed: float  # |velocity| (m/s)
    yaw: float  # 偏航角 (rad), 与飞行方向独立
    yaw_rate: float  # rad/s
    pitch: float  # 俯仰 (rad), 向前加速时低头 (< 0)
    roll: float  # 横滚 (rad), 向左加速时左侧下沉 (< 0)
    command: (
        str  # 正在执行的指令: 'Hold' / 'Velocity' / 'Compass' / 'Waypoints' / 'Trajectory' / 'Forward' / ...
    )
    command_status: (
        str  # 'idle' 没有指令 / 'executing' 正在执行 / 'reached' 上一条指令已经完成 (见 actions/base.py)
    )
    distance_to_goal: float | None  # 到指令终点 (悬停时为悬停点) 的剩余距离 (m), Velocity / Compass 为 None
    power: float  # 当前功率 (W), 见 dynamics/energy.py
    energy_used: float  # reset 之后累计的能耗 (J)
    camera_fov_deg: float  # 机载相机 (竖直向下) 的视场角 (度)
    cover_radius: float  # 相机在地面上的覆盖半径 (m), 随高度变化
