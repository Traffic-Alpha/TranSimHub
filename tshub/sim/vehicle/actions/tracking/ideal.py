"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: IdealTracker ('ideal'): 完美跟踪, 直接取轨迹在 t + dt 时刻的位置, 车辆没有动力学约束 (适合验证规划器本身)
LastEditTime: 2026-11-25
"""

from tshub.sim.vehicle.actions.tracking.plan import Plan, Pose
from tshub.sim.vehicle.actions.tracking.tracker import Tracker


class IdealTracker(Tracker):
    """完美跟踪: 车辆在 t + dt 时刻恰好位于轨迹的参考点 (没有动力学约束, 适合验证规划器本身)"""

    def __init__(self, length: float, max_decel: float = 6.0) -> None:
        # 只接受 max_decel (轨迹结束后的减速度), 其他参数 (例如 BicycleParams 的) 直接报错, 不静默忽略
        super().__init__(length, max_decel)
        self.pose: Pose | None = None
        self.speed = 0.0

    def reset(self, pose: Pose, speed: float) -> None:
        self.pose, self.speed = pose, speed

    def sync(self, pose: Pose) -> None:
        self.pose = pose

    def step(self, plan: Plan, t: float, dt: float) -> tuple[Pose, float]:
        if t + dt <= plan.end_time + 1e-9:  # 还在轨迹上: 直接取 t + dt 时刻的参考点
            (x, y), yaw, self.speed = plan.reference(t + dt)
            self.pose = (x, y, yaw)
            return self.pose, self.speed
        # 这一步跨过 (或已经过了) 轨迹终点: 先到达终点, 速度为最后一段的速度, 剩余的时间用来减速
        brake_time = dt
        if t < plan.end_time - 1e-9:
            _, _, self.speed = plan.reference(plan.end_time)  # 最后一段的速度
            self.pose = (*plan.points[-1], plan.yaws[-1])
            brake_time = t + dt - plan.end_time
        self.pose, self.speed = self._brake(self.pose, self.speed, brake_time)
        return self.pose, self.speed
