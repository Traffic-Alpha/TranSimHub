"""
@Author: WANG Maonan
@Date: 2023-08-23 20:12:34
@Description: 飞行器模块, obs['aircraft'] = {aircraft_id: AircraftState}
+ 飞行器不在 SUMO 中, 由 tshub 自己积分: 指令 -> Task -> 设定值 (actions/) -> 动力学 (dynamics/);
+ actions['aircraft'] = {aircraft_id: command}, 新的指令替换旧的, 没有新指令时继续执行旧的,
  执行完后悬停在终点; 初始状态为悬停;
+ info['ready']['aircraft']: 可以接受新指令的飞行器 = 空闲 / 已完成的, 以及正在执行连续指令 (Velocity / Compass) 的;
+ cover_radius 是机载相机 (竖直向下) 在地面上拍到的范围, 见 camera_cover_radius;
+ 开启 sumo-gui 时, 在 GUI 中画出飞行器的位置与相机覆盖范围 (仅用于调试);
+ 阵风的随机数种子: 模块的种子 (由 env.reset 的种子派生) 再按飞行器 id 派生, 每架飞行器、每一轮都不同.
LastEditTime: 2026-11-25
"""

import logging
import math
from pathlib import Path
from typing import Any

from tshub.sim.aircraft.actions import HoldTask, Task, directions, make_task
from tshub.sim.aircraft.dynamics import Body, EnergyParams, create_dynamics, propulsion_power
from tshub.sim.aircraft.state import AircraftState
from tshub.sim.base_module import BaseModule, state_dict
from tshub.sim.seeding import derive_seed
from tshub.sim.utils.trajectory import wrap_angle

logger = logging.getLogger(__name__)

_ICON = str(Path(__file__).with_name("aircraft.png"))


def camera_cover_radius(position, camera_fov_deg: float) -> float:
    r"""相机地面覆盖半径 (针孔相机, 云台保持镜头竖直向下): cover_radius = h * tan(FOV / 2)

    飞行器高度为 h, 相机视场角为 FOV (度), 视场边缘的光线与竖直方向的夹角为 FOV / 2,
    落到地面上离正下方的距离就是覆盖半径 (地面看作平面, 图像的矩形视野用圆近似):

               * <----- aircraft (camera)
              /|\
             / | \   FOV / 2
            /  |h \
           - - + - -
              r = h * tan(FOV / 2)

    飞得越高看到的范围越大 (但每个像素对应的地面距离也越大, 远处的小目标会看不清).
    需要别的模型 (例如考虑分辨率的可检测范围) 时, 通过 AircraftConfig.custom_update_cover_radius 替换.
    """
    height = max(position[2], 0.0)
    return height * math.tan(math.radians(camera_fov_deg) / 2)


class Aircraft:
    """一架飞行器: 当前的 Task (actions/) + 动力学 (dynamics/) + 能耗

    每一步 advance(dt): 分成若干个积分步 h, 每个积分步
        setpoint = task.setpoint(body, t)      指令 -> 目标速度 / 偏航
        dynamics.step(body, setpoint, h)       更新位置 / 速度 / 姿态
        energy += P * h                         功率见 dynamics/energy.py
    task 完成后换成 HoldTask (悬停在终点, 状态 'reached').
    """

    def __init__(self, aircraft_id: str, config, seed=None) -> None:
        directions(config.action_type)  # 检查离散动作的类型
        self.id = aircraft_id
        self.config = config
        params = dict(config.dynamics_params or {})
        if config.dynamics == "multirotor":
            params.setdefault("seed", seed)  # 阵风的随机数
        self.dynamics = create_dynamics(config.dynamics, params)
        self.energy_params = EnergyParams(**(config.energy_params or {}))
        self.cover_radius_fn = config.custom_update_cover_radius or camera_cover_radius
        if len(config.position) != 3 or not all(math.isfinite(float(c)) for c in config.position):
            raise ValueError(f"飞行器 {aircraft_id} 的初始位置需要是 3 个有限数, 现在是 {config.position!r}.")
        if not math.isfinite(float(config.yaw)):
            raise ValueError(f"飞行器 {aircraft_id} 的初始偏航角需要是有限数, 现在是 {config.yaw!r}.")
        self.body = Body(position=[float(c) for c in config.position], yaw=wrap_angle(float(config.yaw)))
        self.dynamics.ground(self.body)
        self.task: Task = HoldTask(self.body)
        self.time = 0.0  # 飞行器自己的时间 (s), 指令中的时间都是相对的
        self.power = self._power()
        self.energy_used = 0.0

    def set_command(self, command) -> None:
        self.task = self.prepare_command(command)

    def prepare_command(self, command) -> Task:
        return make_task(
            command,
            self.body,
            self.time,
            self.config.action_type,
            self.id,
            min_altitude=self.dynamics.min_altitude,
        )

    def advance(self, dt: float) -> None:
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError(f"飞行器推进步长 dt 需要为正有限数, 现在是 {dt}.")
        n = max(1, math.ceil(dt / self.dynamics.substep - 1e-9))
        h = dt / n
        t0 = self.time
        for k in range(n):
            t_sub = t0 + k * h
            setpoint = self.task.setpoint(self.body, t_sub, h, self.dynamics)
            if self.task.done:  # 完成: 悬停在终点 (没有终点时悬停在当前位置), 偏航保持
                self.task = HoldTask(self.body, self.task.goal, self.task.goal_yaw, status="reached")
                setpoint = self.task.setpoint(self.body, t_sub, h, self.dynamics)
            self.dynamics.step(self.body, setpoint, h)
            self.time = t0 + (k + 1) * h
            self.power = self._power()
            self.energy_used += self.power * h  # 能耗 = ∫ P dt (矩形法)
        self.time = t0 + dt
        if not self.task.done and self.task.check_done(self.body, self.time):
            self.task.done = True
            self.task = HoldTask(self.body, self.task.goal, self.task.goal_yaw, status="reached")

    def _power(self) -> float:
        """功率使用相对空气的水平速度 (有风时逆风更耗电)"""
        wind = self.dynamics.wind_at()
        v = self.body.velocity
        airspeed = math.hypot(v[0] - wind[0], v[1] - wind[1])
        return propulsion_power(airspeed, v[2], self.energy_params)

    @property
    def ready(self) -> bool:
        return self.task.continuous or self.task.status != "executing"

    def state(self) -> AircraftState:
        b = self.body
        position = tuple(b.position)
        return AircraftState(
            id=self.id,
            aircraft_type=self.config.aircraft_type,
            position=position,
            velocity=tuple(b.velocity),
            speed=math.sqrt(sum(c * c for c in b.velocity)),
            yaw=b.yaw,
            yaw_rate=b.yaw_rate,
            pitch=b.pitch,
            roll=b.roll,
            command=self.task.name,
            command_status=self.task.status,
            distance_to_goal=self.task.distance_to_goal(b),
            power=self.power,
            energy_used=self.energy_used,
            camera_fov_deg=self.config.camera_fov_deg,
            cover_radius=self.cover_radius_fn(
                position, self.config.camera_fov_deg
            ),  # 高度变化后覆盖半径也会变
        )


class AircraftModule(BaseModule):
    name = "aircraft"

    def __init__(self, sumo, clock, configs: dict[str, Any], seed=None, gui: bool = False) -> None:
        super().__init__(sumo, clock, configs, seed)
        self.gui = gui
        self.aircraft = {
            aircraft_id: Aircraft(aircraft_id, config, derive_seed(seed, aircraft_id))
            for aircraft_id, config in configs.items()
        }
        for aircraft_id, aircraft in self.aircraft.items():
            logger.info(f"SIM: Init Aircraft {aircraft_id} ({aircraft.config.dynamics}).")
            # 飞行器不在 SUMO 中, 只有打开 sumo-gui 调试时才画出来:
            # poi 是飞行器图标, polygon 是地面覆盖范围 (圆用 n 边形近似)
            if gui:
                gui_id = self._gui_id(aircraft_id)
                x, y, _ = aircraft.body.position
                sumo.poi.add(gui_id, x, y, (255, 255, 255, 255), imgFile=_ICON, width=10, height=10, layer=50)
                sumo.polygon.add(
                    gui_id, self._circle(aircraft.state()), (*aircraft.config.color, 100), layer=50
                )

    @staticmethod
    def _gui_id(aircraft_id: str) -> str:
        return f"tshub_aircraft_{aircraft_id}"

    @staticmethod
    def _circle(state: AircraftState, n: int = 30) -> list[tuple[float, float]]:
        """覆盖范围的圆: (x + r*cos(2*pi*i/n), y + r*sin(2*pi*i/n)), i = 0..n (首尾闭合)"""
        x, y = state.position[0], state.position[1]
        r = max(state.cover_radius, 1e-3)
        return [
            (x + r * math.cos(2 * math.pi * i / n), y + r * math.sin(2 * math.pi * i / n))
            for i in range(n + 1)
        ]

    def prepare(self, actions):
        return {
            name: self.aircraft[name].prepare_command(command)
            for name, command in actions.items()
            if command is not None
        }

    def apply(self, actions: dict[str, Task]) -> None:
        for name, task in actions.items():
            self.aircraft[name].task = task

    def advance(self) -> None:
        """在 simulationStep 之后调用: 飞行器与 SUMO 使用同一个仿真步长, 保证时间同步"""
        for aircraft_id, aircraft in self.aircraft.items():
            aircraft.advance(self.clock.step_s)
            if self.gui:
                gui_id = self._gui_id(aircraft_id)
                state = aircraft.state()
                self.sumo.poi.setPosition(gui_id, *state.position[:2])
                self.sumo.polygon.setShape(gui_id, self._circle(state))

    def observe(self) -> dict[str, dict[str, Any]]:
        return {aircraft_id: state_dict(a.state()) for aircraft_id, a in self.aircraft.items()}

    def ready(self) -> list[str]:
        return [aircraft_id for aircraft_id, a in self.aircraft.items() if a.ready]
