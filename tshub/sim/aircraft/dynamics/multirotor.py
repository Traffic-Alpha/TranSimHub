"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 多旋翼 (四旋翼) 的简化动力学 + 串级控制器 (默认的飞行器模型)
偏航与飞行方向独立 (可以侧飞 / 原地转向), 水平运动通过倾斜机身产生, 因此有惯性, 加速时会低头.

控制结构 (串级, 与 PX4 多旋翼位置控制器相同: 位置环 -> 速度环 -> 加速度 -> 姿态, 见 PX4 mc_pos_control):
    1. 速度环 (水平, PI + 阻力前馈):
           a_cmd = k_vel * (v_sp - v) + k_vel_i * ∫(v_sp - v) dt + k_drag * v
       最后一项抵消下面的线性阻力 (前馈); 积分项消除风等未建模扰动造成的静差.
       水平加速度的模长限制在 g * tan(max_tilt) 以内; 饱和时停止积分 (conditional integration 抗积分饱和).
    2. 加速度 -> 期望姿态 (准静态受力平衡, Mahony et al., "Multirotor Aerial Vehicles", IEEE RAM 2012):
           推力 T 沿机体 z 轴, 竖直方向 T*cos(theta) = m*g, 水平方向 T*sin(theta) = m*a  =>  tan(theta) = a / g
       把世界坐标系的加速度旋转到机体坐标系 (绕 z 轴转 -yaw) 后, 得到前向 / 左向分量:
           pitch_des = -atan(a_forward / g)   (向前加速需要低头, pitch < 0)
           roll_des  = -atan(a_left / g)      (向左加速需要左侧下沉, roll < 0)
    3. 姿态环: 一阶滞后 theta' = (theta_des - theta) / tau_att, 精确离散为 theta += (1 - exp(-h / tau_att)) * (theta_des - theta).
    4. 实际的水平加速度由实际姿态产生, 并受到空气阻力 (相对空气的速度, 风通过这一项作用在飞行器上):
           a = g * tan(theta) (旋转回世界坐标系) - k_drag * (v - v_wind)
       线性阻力 (rotor drag 近似与相对空速成正比): Martin & Salaün, "The True Role of Accelerometer Feedback
       in Quadrotor Control", ICRA 2010. k_drag = 0.15 1/s 时 12 m/s 巡航的倾角约 atan(0.15*12/9.81) ≈ 10 度.
    5. 竖直方向: 推力直接控制, a_z = k_vz * (vz_sp - vz), 限制在 ±max_vertical_accel.
    6. 偏航: r = k_yaw * wrap(yaw_sp - yaw) 或给定的角速度, 限制在 ±max_yaw_rate.
    积分: 半隐式欧拉 (先更新速度, 再用新速度更新位置), 步长 substep.

阵风: 一阶 Gauss-Markov (Ornstein-Uhlenbeck) 过程, 每个水平分量用精确离散公式更新 (Gillespie, Phys. Rev. E 1996):
    g_{k+1} = g_k * exp(-h / tau) + sigma * sqrt(1 - exp(-2h / tau)) * N(0, 1)
    稳态标准差为 sigma, 相关时间为 tau (简化的 Dryden 湍流模型).
LastEditTime: 2026-11-25
"""

import math
import random
from dataclasses import dataclass

from tshub.sim.aircraft.dynamics.base import AircraftDynamics, Body, Setpoint
from tshub.sim.utils.trajectory import wrap_angle

G = 9.81  # 重力加速度 (m/s^2)


@dataclass
class MultirotorParams:
    """多旋翼参数, 通过 AircraftConfig.dynamics_params 修改. 默认值接近 1.5 kg 级别的四旋翼"""

    max_speed: float = 15.0  # 最大水平速度 (m/s)
    max_climb_rate: float = 4.0  # 最大上升速度 (m/s)
    max_descent_rate: float = 3.0  # 最大下降速度 (m/s)
    max_tilt: float = math.radians(30.0)  # 最大倾角 (rad), 决定最大水平加速度 g * tan(max_tilt) ≈ 5.7 m/s^2
    tau_att: float = 0.15  # 姿态环的时间常数 (s)
    max_yaw_rate: float = math.radians(90.0)  # 最大偏航角速度 (rad/s)
    max_vertical_accel: float = 4.0  # 最大竖直加速度 (m/s^2)
    drag: float = 0.15  # 线性阻力系数 k_drag (1/s)
    k_pos: float = 1.0  # 位置环增益 (1/s), 控制层飞向目标点时使用
    k_vel: float = 2.0  # 水平速度环比例增益 (1/s)
    k_vel_i: float = 0.4  # 水平速度环积分增益 (1/s^2)
    k_vz: float = 2.0  # 竖直速度环增益 (1/s)
    k_yaw: float = 2.0  # 偏航角增益 (1/s)
    brake_ratio: float = 0.5  # 规划刹车时只使用最大水平加速度的这个比例, 留出余量给速度环
    wind: tuple[float, float, float] = (0.0, 0.0, 0.0)  # 恒定风速 (m/s), 只有水平分量起作用
    gust_std: float = 0.0  # 阵风的标准差 (m/s), 0 表示没有阵风
    gust_tau: float = 2.0  # 阵风的相关时间 (s)
    min_altitude: float = 0.0  # 最低高度 (m)
    substep: float = 0.02  # 积分步长 (s)
    seed: int | None = None  # 阵风的随机数种子, 在环境中由 AircraftModule 按 env.reset 的种子和飞行器 id 设置

    def __post_init__(self) -> None:
        for name in (
            "max_speed",
            "max_climb_rate",
            "max_descent_rate",
            "tau_att",
            "max_yaw_rate",
            "max_vertical_accel",
            "k_pos",
            "k_vel",
            "k_vz",
            "k_yaw",
            "gust_tau",
            "substep",
        ):
            val = getattr(self, name)
            if not math.isfinite(val) or val <= 0:
                raise ValueError(f"MultirotorParams.{name} 需要为正有限数, 现在是 {val}.")
        if not math.isfinite(self.max_tilt) or not (0.0 < self.max_tilt < math.pi / 2):
            raise ValueError(f"MultirotorParams.max_tilt 需要在 (0, pi/2) 中, 现在是 {self.max_tilt}.")
        if not math.isfinite(self.brake_ratio) or not (0.0 < self.brake_ratio <= 1.0):
            raise ValueError(f"MultirotorParams.brake_ratio 需要在 (0, 1] 中, 现在是 {self.brake_ratio}.")
        for name in ("drag", "k_vel_i", "gust_std"):
            val = getattr(self, name)
            if not math.isfinite(val) or val < 0:
                raise ValueError(f"MultirotorParams.{name} 需要为非负有限数, 现在是 {val}.")
        if not math.isfinite(self.min_altitude):
            raise ValueError(f"MultirotorParams.min_altitude 需要为有限数, 现在是 {self.min_altitude}.")
        if len(self.wind) != 3 or not all(math.isfinite(c) for c in self.wind):
            raise ValueError(f"MultirotorParams.wind 需要是 3 个有限数, 现在是 {self.wind!r}.")


class MultirotorDynamics(AircraftDynamics):
    def __init__(self, **params) -> None:
        self.p = MultirotorParams(**params)
        super().__init__(
            self.p.max_speed,
            self.p.max_climb_rate,
            self.p.max_descent_rate,
            self.p.max_yaw_rate,
            self.p.min_altitude,
        )
        self.substep = self.p.substep
        self.max_accel = G * math.tan(self.p.max_tilt)  # 倾角限制对应的最大水平加速度
        self.integral = [0.0, 0.0]  # 速度环的积分项 ∫(v_sp - v) dt
        self.gust = [0.0, 0.0]  # 当前的阵风 (m/s)
        self.rng = random.Random(self.p.seed)

    def position_gain(self, h: float) -> float:
        return self.p.k_pos

    @property
    def braking_accel(self) -> float:
        return self.p.brake_ratio * self.max_accel

    def wind_at(self) -> tuple[float, float]:
        """当前的水平风速 = 恒定风 + 阵风 (能耗模型需要相对空气的速度)"""
        return self.p.wind[0] + self.gust[0], self.p.wind[1] + self.gust[1]

    def step(self, body: Body, setpoint: Setpoint, h: float) -> None:
        p = self.p
        v_sp = self.limit_velocity(setpoint.velocity)
        v = body.velocity
        cos_yaw, sin_yaw = math.cos(body.yaw), math.sin(body.yaw)

        # 1. 速度环: a_cmd = k_vel * e + k_vel_i * ∫e + k_drag * v (阻力前馈)
        error = [v_sp[0] - v[0], v_sp[1] - v[1]]
        a_cmd = [p.k_vel * error[i] + p.k_vel_i * self.integral[i] + p.drag * v[i] for i in range(2)]
        norm = math.hypot(*a_cmd)
        if norm > self.max_accel:  # 倾角饱和: 按比例缩小, 仅在误差与积分反号时允许退饱和 (抗积分饱和)
            a_cmd = [a * self.max_accel / norm for a in a_cmd]
            self.integral = [
                self.integral[i] + error[i] * h if error[i] * self.integral[i] < 0 else self.integral[i]
                for i in range(2)
            ]
        else:
            self.integral = [self.integral[i] + error[i] * h for i in range(2)]

        # 2. 加速度 -> 期望姿态: 旋转到机体坐标系 (forward = ax*cos + ay*sin, left = -ax*sin + ay*cos), tan(theta) = a / g
        forward = a_cmd[0] * cos_yaw + a_cmd[1] * sin_yaw
        left = -a_cmd[0] * sin_yaw + a_cmd[1] * cos_yaw
        pitch_des, roll_des = -math.atan(forward / G), -math.atan(left / G)

        # 3. 姿态环: 一阶滞后的精确离散
        alpha = 1.0 - math.exp(-h / p.tau_att)
        body.pitch += alpha * (pitch_des - body.pitch)
        body.roll += alpha * (roll_des - body.roll)

        # 4. 实际姿态产生的加速度 (机体 -> 世界) 减去相对空气的阻力
        self._update_gust(h)
        wind_x, wind_y = self.wind_at()
        a_forward, a_left = G * math.tan(-body.pitch), G * math.tan(-body.roll)
        ax = a_forward * cos_yaw - a_left * sin_yaw - p.drag * (v[0] - wind_x)
        ay = a_forward * sin_yaw + a_left * cos_yaw - p.drag * (v[1] - wind_y)

        # 5. 竖直方向: a_z = k_vz * (vz_sp - vz), 限幅
        az = max(-p.max_vertical_accel, min(p.max_vertical_accel, p.k_vz * (v_sp[2] - v[2])))

        # 6. 偏航
        body.yaw_rate = self.yaw_rate_command(body, setpoint, p.k_yaw)

        # 积分 (半隐式欧拉): 先速度, 再用新的速度更新位置
        body.velocity = [v[0] + ax * h, v[1] + ay * h, v[2] + az * h]
        body.position = [body.position[i] + body.velocity[i] * h for i in range(3)]
        body.yaw = wrap_angle(body.yaw + body.yaw_rate * h)
        self.ground(body)

    def _update_gust(self, h: float) -> None:
        """阵风: Ornstein-Uhlenbeck 过程的精确离散 g' = g * e^{-h/tau} + sigma * sqrt(1 - e^{-2h/tau}) * N(0, 1)"""
        if self.p.gust_std <= 0:
            return
        decay = math.exp(-h / self.p.gust_tau)
        scale = self.p.gust_std * math.sqrt(1.0 - decay * decay)
        self.gust = [g * decay + scale * self.rng.gauss(0.0, 1.0) for g in self.gust]
