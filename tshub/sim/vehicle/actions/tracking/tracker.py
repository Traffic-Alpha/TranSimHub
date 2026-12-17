"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 跟踪器的接口: 每个仿真步长给出车辆的新位姿 (车头中心 x, y, yaw) 与速度, 由 VehicleModule 用 moveToXY 写入 SUMO.
每辆车一个跟踪器, 保存模型的内部状态 (速度, 转角); 新的 Waypoints 只替换 Plan, 跟踪器保留.
两种实现: ideal.py (完美跟踪) / bicycle.py (自行车模型 + Stanley).
LastEditTime: 2026-11-25
"""

import math

from tshub.sim.vehicle.actions.tracking.plan import Plan, Pose


class Tracker:
    """跟踪器的接口: 每个仿真步长调用一次 step, 返回 (车头位姿, 速度)"""

    def __init__(self, length: float, max_decel: float = 6.0) -> None:
        if not math.isfinite(length) or length <= 0:
            raise ValueError(f"Tracker.length 需要是正有限数, 现在是 {length}.")
        if not math.isfinite(max_decel) or max_decel <= 0:
            raise ValueError(f"Tracker.max_decel 需要是正有限数, 现在是 {max_decel}.")
        self.length = float(length)  # 车长 (m)
        self.max_decel = float(max_decel)  # 轨迹结束后的减速度 (m/s^2)

    def reset(self, pose: Pose, speed: float) -> None:
        """开始跟踪一条新的轨迹时, 从车辆当前的状态开始"""

    def sync(self, pose: Pose) -> None:
        """SUMO 中的位置与跟踪器不一致时 (例如发生碰撞后被移动), 以 SUMO 为准"""

    def step(self, plan: Plan, t: float, dt: float) -> tuple[Pose, float]:
        """从 t 推进到 t + dt"""
        raise NotImplementedError

    def _brake(self, pose: Pose, speed: float, dt: float) -> tuple[Pose, float]:
        """轨迹已经结束: 保持朝向直行, 以 max_decel 减速. 匀减速运动的位移 d = v*dt - a*dt^2/2 (速度到 0 后不再移动)"""
        x, y, yaw = pose
        new_speed = max(0.0, speed - self.max_decel * dt)
        distance = (speed + new_speed) / 2 * dt  # 梯形法, 与匀减速公式等价, 并自动处理中途停车的情况
        if speed > 0 and new_speed == 0:  # 在这一步中途停下: d = v^2 / (2a)
            distance = speed * speed / (2 * self.max_decel)
        return (x + distance * math.cos(yaw), y + distance * math.sin(yaw), yaw), new_speed
