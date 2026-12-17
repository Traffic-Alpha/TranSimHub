"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 飞行器的动作 (actions['aircraft'] = {aircraft_id: command}), 每种动作一个文件 (指令 + 执行它的 Task):
+ velocity.py: Velocity, 连续速度;
+ compass.py: Compass(speed, index), 离散方向;
+ waypoints.py: Waypoints, 依次飞过每个点;
+ trajectory.py: Trajectory, 按时间到达每个点;
+ macro.py: Forward / Turn / Ascend / Descend / Stop, VLN 宏动作;
+ base.py: Task 基类与 Hold (悬停).

参考 AirSim (moveByVelocity / moveToPosition / moveOnPath / rotateToYaw), PX4 offboard setpoint,
以及 AerialVLN / OpenFly / CityNav 中以机体为参考的离散动作. 所有指令最后都转换为
「速度 + 偏航」的设定值 (setpoint), 由 dynamics/ 中的模型执行 (每种指令的 Task).

三类指令:
+ 连续控制 (RL / VLA): Velocity(vx, vy, vz, ...), 离散动作 Compass(speed, index) (方向表见 Compass);
+ 轨迹 (规划 / 多机协同 / VLA action chunk): Waypoints([(x, y, z), ...]) 依次飞过每个点,
  Trajectory([(t, x, y, z), ...]) 在指定时刻到达指定位置 (多架飞行器可以按时间同步);
+ 宏动作 (VLN): Forward(m) / Turn(rad) / Ascend(m) / Descend(m) / Stop(), 以收到指令时的机体为参考.
另有 Hold() 原地悬停. 新的指令会替换旧的; 没有新指令时继续执行旧的, 执行完后悬停在终点.

角度约定: yaw 为数学角度 (弧度, +x 为 0, 逆时针为正), 与 tshub.sim.utils.trajectory 一致;
机体坐标系 'body': x 向前 (机头), y 向左, z 向上, 只随 yaw 旋转 (不考虑俯仰/横滚).
LastEditTime: 2026-11-25
"""

from tshub.sim.aircraft.actions.base import Hold, HoldTask, Task
from tshub.sim.aircraft.actions.compass import ACTION_TYPES, Compass, compass_task, directions
from tshub.sim.aircraft.actions.macro import MACROS, Ascend, Descend, Forward, Stop, Turn, macro_task
from tshub.sim.aircraft.actions.trajectory import Trajectory, TrajectoryTask
from tshub.sim.aircraft.actions.velocity import Velocity, VelocityTask
from tshub.sim.aircraft.actions.waypoints import Waypoints, WaypointsTask

__all__ = [
    "ACTION_TYPES",
    "Ascend",
    "Compass",
    "Descend",
    "Forward",
    "Hold",
    "HoldTask",
    "MACROS",
    "Stop",
    "Task",
    "Trajectory",
    "TrajectoryTask",
    "Turn",
    "Velocity",
    "VelocityTask",
    "Waypoints",
    "WaypointsTask",
    "compass_task",
    "directions",
    "macro_task",
    "make_task",
]


def make_task(command, body, t: float, action_type: str, aircraft_id: str, min_altitude: float = 0.0) -> Task:
    """将一条飞行指令转换为可直接执行的任务。"""
    if isinstance(command, Compass):
        return compass_task(command, body, t, action_type)
    if isinstance(command, Velocity):
        return VelocityTask(body, command, t)
    if isinstance(command, Waypoints):
        return WaypointsTask(body, command)
    if isinstance(command, Trajectory):
        return TrajectoryTask(body, command, t)
    if isinstance(command, MACROS):
        return macro_task(command, body, min_altitude=min_altitude)
    if isinstance(command, Hold):
        return HoldTask(body)
    raise TypeError(
        f"飞行器 {aircraft_id} 不支持的指令 {type(command).__name__}, 见 tshub.sim.aircraft.actions."
    )
