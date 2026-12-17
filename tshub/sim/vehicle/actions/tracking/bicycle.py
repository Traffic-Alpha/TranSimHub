"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: BicycleTracker ('bicycle', 默认): 运动学自行车模型 + Stanley 横向控制 + 纵向 P 控制
考虑最大加 / 减速度、最大转角与转角速度, 一个仿真步长内用更小的步长 (substep) 积分; 轨迹走完之后以 max_decel 减速到停车.
LastEditTime: 2026-11-25
"""

import bisect
import math
from dataclasses import dataclass

from tshub.sim.utils.trajectory import (
    cumulative_length,
    point_at_distance,
    project_to_polyline,
    segment_directions,
    wrap_angle,
)
from tshub.sim.vehicle.actions.tracking.plan import Plan, Pose
from tshub.sim.vehicle.actions.tracking.tracker import Tracker


@dataclass
class BicycleParams:
    """自行车模型与控制器的参数, 通过 VehicleConfig.tracker_params 修改"""

    wheelbase_ratio: float = 0.58  # 轴距 / 车长, 5 m 的车约 2.9 m
    front_overhang_ratio: float = 0.18  # 前悬 (车头到前轴) / 车长
    max_accel: float = 3.0  # 最大加速度 (m/s^2)
    max_decel: float = 6.0  # 最大减速度 (m/s^2)
    max_steer: float = 0.6  # 最大前轮转角 (rad, 约 34 度)
    max_steer_rate: float = 1.0  # 最大转角速度 (rad/s)
    max_speed: float = 30.0  # 最大速度 (m/s)
    k_lateral: float = 2.5  # Stanley: 横向误差增益 (1/s)
    k_soft: float = 1.0  # Stanley: 低速时的软化项 (m/s), 避免 v -> 0 时转角发散
    k_speed: float = 1.5  # 纵向控制: 速度误差增益 (1/s)
    k_position: float = 0.5  # 纵向控制: 沿轨迹的位置误差增益 (1/s^2)
    substep: float = 0.02  # 积分步长 (s)

    def __post_init__(self) -> None:
        for name in (
            "wheelbase_ratio",
            "max_accel",
            "max_decel",
            "max_steer_rate",
            "max_speed",
            "k_soft",
            "k_speed",
            "substep",
        ):
            val = getattr(self, name)
            if not math.isfinite(val) or val <= 0:
                raise ValueError(f"BicycleParams.{name} 需要是正有限数, 现在是 {val}.")
        for name in ("front_overhang_ratio", "k_lateral", "k_position"):
            val = getattr(self, name)
            if not math.isfinite(val) or val < 0:
                raise ValueError(f"BicycleParams.{name} 需要是非负有限数, 现在是 {val}.")
        if not math.isfinite(self.max_steer) or not (0 < self.max_steer < math.pi / 2):
            raise ValueError(f"BicycleParams.max_steer 需要在 (0, pi/2) 之间, 现在是 {self.max_steer}.")


class BicycleTracker(Tracker):
    r"""运动学自行车模型 + Stanley 横向控制 + 纵向 P 控制

    1. 车辆模型: 后轴中心为参考点的运动学自行车模型 (Rajamani, Vehicle Dynamics and Control, 2012;
       Kong et al., "Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design", IV 2015):
            x'   = v * cos(psi)
            y'   = v * sin(psi)
            psi' = v * tan(delta) / L        (L 为轴距, delta 为前轮转角)
            v'   = a
       低速时侧滑很小, 这个模型足够准确; 用半隐式欧拉积分 (先更新 v, 再更新位置), 步长为 substep.
    2. 横向控制: Stanley (Hoffmann et al., "Autonomous Automobile Trajectory Tracking for
       Off-Road Driving", ACC 2007), 以前轴中心为参考点:
            delta = (theta_path - psi) + atan2(k_lateral * e, k_soft + v)
       第一项消除朝向误差, 第二项消除横向误差 e (轨迹在前轴左侧时 e > 0, 需要向左打方向);
       再限制 |delta| <= max_steer, |delta'| <= max_steer_rate.
       为什么不用纯跟踪 (pure pursuit): 纯跟踪以后轴为参考点, 需要把「车头轨迹」换算成「后轴轨迹」.
       沿切线平移 d 会把弯道上的后轴放在半径 sqrt(R^2 + d^2) 的圆上, 而真实的后轴在 sqrt(R^2 - d^2) 上,
       误差约 d^2 / R (车头到后轴 3.8 m、R = 15 m 时约 1 m). Stanley 以前轴为参考点, 前轴到车头只有前悬
       (约 0.9 m), 同样的换算误差只有约 0.05 m.
    3. 纵向控制: 跟踪轨迹的时间, 不只是形状. 参考点 p_ref 是轨迹上按时间插值得到的弧长 s_ref 处的点,
       e_long 是 p_ref 在车头方向上领先前轴的距离,
            a = k_speed * (v_ref(t + tau) - v) + k_position * e_long,   e_long = (p_ref - p_axle) · (cos(psi), sin(psi))
       再限制在 [-max_decel, max_accel].
       + 速度前馈: 只用 v_ref(t) 时是一阶滞后系统 (时间常数 1/k_speed), 减速时要等速度误差积累到 a_ref / k_speed
         才能达到需要的减速度, 10 m/s 时会落后约 6 m (在停止线前刹车晚). 取 tau = 1/k_speed 时,
         由一阶泰勒展开 v_ref(t + tau) ≈ v_ref(t) + tau * a_ref, 上式等价于 a = a_ref + k_speed * (v_ref - v) + ...,
         即「参考加速度前馈 + 速度反馈」, 不需要对分段常速的 v_ref 求导.
       + 位置项: 只有速度项时车辆会在轨迹上越落越远, 位置项把它拉回来. e_long 是有符号的: 参考点在车辆后方
         (例如冲过了终点) 时为负, 车辆会减速, 而弧长差 s_ref - s 因为投影被截断在轨迹起点而不能变为负数, 所以不用它.
       + 停车点: 轨迹末尾的点重合时 (规划器要求在这里停车, 例如红灯), 上面的 P 控制只会让速度指数衰减,
         车辆会慢慢「蹭」过停车点. 这时再用匀减速公式 v^2 = 2 * a * d 限制加速度:
            a <= -v^2 / (2 * d),   d 为前轴到停车点 (沿车头方向) 的距离, d <= 0 时以 max_decel 刹车.
    4. 不支持倒车: 轨迹在车辆后方时 (投影点处轨迹方向与车头方向相差超过 90 度, 例如车辆冲过了终点,
       新的轨迹又要求回到终点), 以 max_decel 刹车, 方向回正, 而不是原地打满方向绕圈.

    参考点之间的换算 (psi 为车辆朝向, d_axle = 前悬, d_front = 前悬 + 轴距):
        前轴 = 车头 - d_axle * (cos(psi), sin(psi)),  后轴 = 车头 - d_front * (cos(psi), sin(psi))
    """

    def __init__(self, length: float, **params) -> None:
        self.p = BicycleParams(**params)
        super().__init__(length, max_decel=self.p.max_decel)
        self.wheelbase = self.p.wheelbase_ratio * length
        self.d_axle = self.p.front_overhang_ratio * length  # 车头到前轴
        self.d_front = self.d_axle + self.wheelbase  # 车头到后轴
        self.x = self.y = self.yaw = self.v = self.steer = 0.0  # 后轴中心的状态
        # 当前轨迹的前轴路径 (点, 弧长, 每段方向, 停车点), 只算一次. 用 plan 对象本身判断是否换了轨迹:
        # 引用一直保留, 不会像 id(plan) 那样在旧轨迹被释放后被新轨迹复用同一个地址
        self._axle_plan: Plan | None = None
        self._axle: tuple | None = None
        self._search_index = 0  # 上一次投影所在的段, 从这里继续搜索

    # -- 参考点的换算 --
    def _front(self) -> Pose:
        return (
            self.x + self.d_front * math.cos(self.yaw),
            self.y + self.d_front * math.sin(self.yaw),
            self.yaw,
        )

    def reset(self, pose: Pose, speed: float) -> None:
        self.sync(pose)
        self.v, self.steer = speed, 0.0
        self._axle_plan, self._axle, self._search_index = None, None, 0

    def sync(self, pose: Pose) -> None:
        """SUMO 中的位置与模型不一致时 (例如发生碰撞后被移动), 以 SUMO 为准, 速度和转角保持"""
        x, y, yaw = pose
        self.x, self.y, self.yaw = x - self.d_front * math.cos(yaw), y - self.d_front * math.sin(yaw), yaw
        self._search_index = 0

    def _axle_path(self, plan: Plan):
        """车头轨迹沿切线平移到前轴: axle_i = p_i - d_axle * (cos(yaw_i), sin(yaw_i))"""
        if self._axle_plan is not plan:
            # 换了一条轨迹 (包括执行中被新的 Waypoints 替换): 投影从新轨迹的第一段开始搜索,
            # 旧轨迹的段号对新轨迹没有意义 (超出新轨迹段数时投影会一直停在起点)
            self._search_index = 0
            path = [
                (px - self.d_axle * math.cos(h), py - self.d_axle * math.sin(h))
                for (px, py), h in zip(plan.points, plan.yaws)
            ]
            cum_s = cumulative_length(path)
            # 每一段的方向 (短段沿用前一段): 零长度段的方向不能由 atan2(0, 0) 得到, 否则会被当成朝 +x
            directions = segment_directions(path, default=plan.yaws[0], min_length=Plan.MIN_SEGMENT)
            # 停车点: 末尾一串重合的点 (相邻点距离 < MIN_SEGMENT) 中的第一个; 最后一段仍在移动时没有停车点
            stop = None
            if len(path) >= 2 and cum_s[-1] - cum_s[-2] < Plan.MIN_SEGMENT:
                j = len(path) - 1
                while j > 0 and cum_s[-1] - cum_s[j - 1] < Plan.MIN_SEGMENT:
                    j -= 1
                stop = path[j]
            self._axle_plan, self._axle = plan, (path, cum_s, directions, stop)
        return self._axle

    @staticmethod
    def _arc_at_time(plan: Plan, cum_s, t: float) -> float:
        """按时间在 (t_i, s_i) 上线性插值得到参考弧长 (每一段匀速, 所以弧长对时间是分段线性的)"""
        times = plan.times
        if t <= times[0]:
            return 0.0
        if t >= times[-1]:
            return cum_s[-1]
        i = bisect.bisect_right(times, t) - 1
        return cum_s[i] + (t - times[i]) / (times[i + 1] - times[i]) * (cum_s[i + 1] - cum_s[i])

    # -- 控制与积分 --
    def step(self, plan: Plan, t: float, dt: float) -> tuple[Pose, float]:
        if t >= plan.end_time - 1e-9:  # 轨迹结束: 沿当前朝向直行减速到停车
            pose, self.v = self._brake(self._front(), self.v, dt)
            self.sync(pose)
            return pose, self.v

        path, cum_s, directions, stop = self._axle_path(plan)
        n = max(1, math.ceil(dt / self.p.substep - 1e-9))
        h = dt / n
        for k in range(n):
            tk = t + k * h
            if tk > plan.end_time + 1e-9:
                accel, steer_cmd = -self.p.max_decel, 0.0
            else:
                ax = self.x + self.wheelbase * math.cos(self.yaw)  # 前轴中心
                ay = self.y + self.wheelbase * math.sin(self.yaw)
                # 前轴在轨迹上的投影 (从上一次的段开始搜索, 避免自交路径上跳回去)
                s, _, self._search_index = project_to_polyline(path, cum_s, (ax, ay), self._search_index)
                (qx, qy), _ = point_at_distance(path, cum_s, s)  # 投影点
                theta = directions[min(self._search_index, len(directions) - 1)] if directions else self.yaw

                # 1. 纵向: a = k_speed * (v_ref(t + tau) - v) + k_position * e_long, tau = 1 / k_speed (速度前馈)
                #    预瞄时刻截断到 plan.end_time, 避免巡航末端或短视距规划被判为越界而急刹
                t_look = min(tk + 1.0 / self.p.k_speed, plan.end_time)
                _, _, v_ref = plan.reference(t_look)
                (rx, ry), _ = point_at_distance(path, cum_s, self._arc_at_time(plan, cum_s, tk))
                e_long = (rx - ax) * math.cos(self.yaw) + (ry - ay) * math.sin(self.yaw)
                accel = self.p.k_speed * (v_ref - self.v) + self.p.k_position * e_long
                if (
                    stop is not None
                ):  # 规划器要求停车: a <= -v^2 / (2d) (匀减速 v^2 = 2ad), 保证在停车点前停下
                    d = (stop[0] - ax) * math.cos(self.yaw) + (stop[1] - ay) * math.sin(self.yaw)
                    accel = min(accel, -self.p.max_decel if d <= 0.01 else -self.v * self.v / (2 * d))
                accel = max(-self.p.max_decel, min(self.p.max_accel, accel))

                # 2. 横向: Stanley. e 为投影点在轨迹左法向 (-sin(theta), cos(theta)) 上相对前轴的偏移,
                #    轨迹在左边 (e > 0) 时向左打方向. 投影点在轨迹终点之后时, 使用最后一段的方向
                e = (qx - ax) * -math.sin(theta) + (qy - ay) * math.cos(theta)
                heading_error = wrap_angle(theta - self.yaw)
                steer_cmd = heading_error + math.atan2(self.p.k_lateral * e, self.p.k_soft + self.v)
                if abs(heading_error) > math.pi / 2:  # 轨迹在车辆后方, 不能倒车: 刹车并回正方向
                    accel, steer_cmd = -self.p.max_decel, 0.0
            steer_cmd = max(-self.p.max_steer, min(self.p.max_steer, steer_cmd))
            # 转角速度限制: 每个 substep 最多变化 max_steer_rate * h
            max_delta = self.p.max_steer_rate * h
            self.steer += max(-max_delta, min(max_delta, steer_cmd - self.steer))

            # 3. 积分 (半隐式欧拉); 不考虑倒车
            self.v = max(0.0, min(self.p.max_speed, self.v + accel * h))
            self.x += self.v * math.cos(self.yaw) * h
            self.y += self.v * math.sin(self.yaw) * h
            self.yaw = wrap_angle(self.yaw + self.v * math.tan(self.steer) / self.wheelbase * h)
        return self._front(), self.v
