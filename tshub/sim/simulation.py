"""
@Author: WANG Maonan
@Date: 2026-11-06 01:14:48
@Description: Synchronous stepping and lifecycle for the enabled simulation modules.
@LastEditTime: 2026-12-15 21:13:16
@LastEditors: WANG Maonan
"""

import logging
import random
from collections.abc import Mapping, Sequence
from tempfile import TemporaryDirectory
from typing import Any

from tshub.scenario import Scenario
from tshub.sim.aircraft import AircraftModule
from tshub.sim.base_module import BaseModule
from tshub.sim.clock import SimClock, to_ms
from tshub.sim.config import (
    AircraftConfig,
    PersonConfig,
    SumoConfig,
    TrafficLightConfig,
    V2XConfig,
    VehicleConfig,
)
from tshub.sim.events import EventInsertion
from tshub.sim.person import PersonModule
from tshub.sim.road import EdgeModule, LaneModule
from tshub.sim.seeding import SEED_MAX, derive_seed
from tshub.sim.settings import SimulationSettings, aircraft_configs, module_config, road_enabled
from tshub.sim.sumo import SumoProcess
from tshub.sim.traffic_light import TrafficLightModule
from tshub.sim.v2x.module import V2XModule
from tshub.sim.vehicle import VehicleModule

logger = logging.getLogger(__name__)


class Simulation:
    def __init__(
        self,
        scenario: Scenario,
        sumo: SumoConfig,
        settings: SimulationSettings,
        vehicle: VehicleConfig | bool | None = None,
        traffic_light: TrafficLightConfig | bool | None = None,
        aircraft: Mapping[str, AircraftConfig | dict[str, Any]] | None = None,
        person: PersonConfig | bool | None = None,
        lane: bool | None = None,
        edge: bool | None = None,
        v2x: V2XConfig | bool | None = None,
    ) -> None:
        """
        Args:
            scenario (Scenario): 本次运行选用的场景和交通方案.
            settings (SimulationSettings): 任务时钟与初始种子。
            sumo (SumoConfig): SUMO 的启动参数.
            vehicle (VehicleConfig | bool, optional): 车辆模块, True 使用默认配置.
            traffic_light (TrafficLightConfig | bool, optional): 信号灯模块, True 控制所有信号灯.
            aircraft (Dict[str, AircraftConfig | dict], optional): {aircraft_id: 初始化参数}.
            person (PersonConfig | bool, optional): 行人模块, True 使用默认配置 (只观测, 没有受控行人).
            lane (bool, optional): 车道级的交通状态.
            edge (bool, optional): 路段级的交通状态.
            v2x (V2XConfig | bool, optional): v2x 消息信道, 节点为联网车辆 / 路侧单元 / 飞行器.
        """
        if not isinstance(sumo, SumoConfig):
            raise TypeError(f"sumo 需要是 SumoConfig, 现在是 {type(sumo).__name__}.")
        self.sumo_config = sumo
        self.settings = settings
        self._end_ms = to_ms(settings.end_time)
        # 每个模块只解析一次。未显式传入 Python 参数时采用场景里的设置。
        self.vehicle_config = module_config(scenario, "vehicle", vehicle, VehicleConfig)
        self.person_config = module_config(scenario, "person", person, PersonConfig)
        self.tls_config = module_config(scenario, "traffic_light", traffic_light, TrafficLightConfig)
        self.lane_enabled = road_enabled(scenario, "lane", lane)
        self.edge_enabled = road_enabled(scenario, "edge", edge)
        self.v2x_config = module_config(scenario, "v2x", v2x, V2XConfig)
        self.aircraft_configs = aircraft_configs(scenario, aircraft)

        self.scenario = scenario
        self.event_insertion = None
        self._event_dir = None
        self.process = SumoProcess(scenario, sumo, settings)
        self.clock = SimClock()  # 仿真时钟, 所有模块共用
        self.modules: dict[str, BaseModule] = {}
        self.episode_seed: int | None = None  # 这一轮的随机数种子
        self._seed_rng: random.Random | None = None  # 不给 seed 的 reset 从这里派生新的种子

    # ------------------------------------------------------------------
    @property
    def sumo(self):
        """当前的 traci connection, 可以直接调用 traci 的接口"""
        return self.process.connection

    def _build_modules(self) -> None:
        # 只实例化启用的模块，逐个注册以便出错时 close() 能清理已建模块
        sumo, clock = self.sumo, self.clock
        self.modules = {}

        def add(module_type, config, **kwargs):
            # 每个模块的种子 = 这一轮的种子按模块名派生
            module = module_type(
                sumo, clock, config, seed=derive_seed(self.episode_seed, module_type.name), **kwargs
            )
            self.modules[module.name] = module

        if self.vehicle_config is not None:
            add(VehicleModule, self.vehicle_config)
        if self.tls_config is not None:
            add(TrafficLightModule, self.tls_config)
        if self.aircraft_configs is not None:
            add(AircraftModule, self.aircraft_configs, gui=self.sumo_config.gui)
        if self.person_config is not None:
            add(PersonModule, self.person_config)
        if self.lane_enabled:
            add(LaneModule, self.scenario.network_config)
        if self.edge_enabled:
            add(EdgeModule, self.scenario.network_config, lane_module=self.modules.get("lane"))
        if self.v2x_config is not None:  # 放在最后: 节点的位置来自其他模块的 obs
            add(V2XModule, self.v2x_config)

    def _observe(self) -> dict[str, Any]:
        # 按模块的顺序 observe; uses_obs 的模块 (v2x) 需要前面模块这一步的 obs
        obs: dict[str, Any] = {}
        for name, module in self.modules.items():
            if module.uses_obs:
                module.synchronize(obs)
            obs[name] = module.observe()
        return obs

    def _info(self) -> dict[str, Any]:
        controllable = {name: m for name, m in self.modules.items() if m.controllable}
        return {
            "done": self.clock.now_ms >= self._end_ms,
            "time": self.clock.time_s,  # 当前仿真时间 (秒)
            "step": self.clock.steps,  # reset 之后走过的步数
            "seed": self.episode_seed,  # 这一轮的随机数种子
            # 只包含可以控制的模块 (实现了 apply 的模块), 只读模块 (lane / edge) 不出现
            "ready": {name: m.ready() for name, m in controllable.items()},
            # 这一步没有执行的动作: 对象不在路网中 / 不受控 / 还没到决策时间
            "rejected": {name: list(m.rejected) for name, m in controllable.items()},
        }

    # ------------------------------------------------------------------
    def reset(
        self, seed: int | None = None, options: dict[str, Any] | None = None
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        """重新开始仿真, 返回 (obs, info)

        Args:
            seed: 这一轮的随机数种子, 之后不给 seed 的 reset 由它依次派生; None 时继续上一次的序列
                (第一次 reset 时使用 任务配置的 seed, 也为 None 时随机).
            options: 与 外部 Wrapper 的接口一致, 目前没有使用.
        """
        if seed is None and self._seed_rng is None:
            seed = self.settings.seed
        if seed is not None and (type(seed) is not int or not 0 <= seed < SEED_MAX):
            raise ValueError(f"seed 需要在 [0, {SEED_MAX}) 范围内, 现在是 {seed!r}.")
        try:
            self._close_modules()
        except Exception:
            self.process.close()
            raise
        if seed is not None:
            self._seed_rng = random.Random(seed)
            self.episode_seed = int(seed)
        else:
            self._seed_rng = self._seed_rng or random.Random()
            self.episode_seed = self._seed_rng.randrange(SEED_MAX)
        try:
            if self.scenario.events:
                # 每次 reset 重建事件时钟和预约状态，不修改场景文件。
                self.process.close()
                if self._event_dir is None:
                    self._event_dir = TemporaryDirectory(prefix="tshub-events-")
                self.event_insertion = EventInsertion.for_scene(self.scenario, self._event_dir.name)
            event_route = self.event_insertion.route if self.event_insertion else None
            self.process.start(self.episode_seed, event_route)
            self.clock.reset(self.sumo)  # 步长和开始时间以 SUMO 为准
            # 模块依赖新的 traci 连接, 每次 reset 都重新创建; 静态路网只在第一次创建
            self._build_modules()
            return self._observe(), self._info()
        except Exception:
            self.close()
            raise

    def step(self, actions: Mapping[str, Mapping[str, Any]] | None = None):
        """执行动作并推进一个仿真步长, 返回 (obs, info)

        Args:
            actions: {模块名: {object_id: action}}, 例如 {'traffic_light': {'J1': 1}, 'vehicle': {...}}.
                没有给出动作的对象保持原来的行为 (例如车辆由 SUMO 控制).
        """
        if self.sumo is None or not self.process.running:
            raise RuntimeError("仿真没有运行, 需要先调用 reset().")
        if actions is not None and not isinstance(actions, Mapping):
            raise TypeError(
                f"actions 需要是 Mapping ({{模块名: {{object_id: action}}}}), 现在是 {type(actions).__name__}."
            )
        if self.clock.now_ms >= self._end_ms:
            raise RuntimeError("Episode finished. Call reset() before stepping again.")
        # Validate the whole batch before touching any object or clearing diagnostics.
        batch = []
        for name, commands in (actions or {}).items():
            if name not in self.modules:
                raise KeyError(f"Module {name!r} is not enabled")
            if commands is None:
                continue
            if not isinstance(commands, Mapping):
                raise TypeError(f"actions[{name!r}] must map object IDs to actions")
            if commands:
                module = self.modules[name]
                batch.append((module, module.prepare(commands)))
        for module in self.modules.values():
            module.rejected.clear()
        for module, commands in batch:
            module.apply(commands)
        for module in self.modules.values():
            module.before_step()

        if self.event_insertion is not None:
            self.event_insertion.before_step(self.sumo, self.clock)
        self.sumo.simulationStep()
        self.clock.tick(self.sumo)
        if self.event_insertion is not None:
            self.event_insertion.after_step(self.sumo)
        for module in self.modules.values():
            module.advance()
        logger.debug(f"SIM: ==> Simulation Time: {self.clock.time_s} <==")

        obs = self._observe()
        return obs, self._info()

    def step_until_ready(
        self,
        actions: Mapping[str, Mapping[str, Any]] | None = None,
        module: str = "aircraft",
        ids: Sequence[str] | None = None,
        max_steps: int | None = None,
    ):
        """执行一次动作, 然后继续推进 (不给新动作) 直到 ids 都出现在 info['ready'][module] 中

        用于宏动作 (例如 VLN 中飞行器的 Forward(5)): 一条指令需要很多个仿真步才能完成.
        中间步骤的 obs / info 不返回; 到达 end_time 或 max_steps 时也会停止.

        Args:
            ids: 需要等待的对象, 默认为 actions[module] 中的对象.
        Returns:
            与 step 相同的 (obs, info)
        """
        if self.sumo is None or not self.process.running:
            raise RuntimeError("仿真没有运行, 需要先调用 reset().")
        if ids is not None and isinstance(ids, str):
            raise TypeError("ids 需要是对象 id 的序列, 不能是 str.")
        if max_steps is not None and max_steps <= 0:
            raise ValueError(f"max_steps 需要大于 0, 现在是 {max_steps}.")
        if module not in self.modules or not self.modules[module].controllable:
            raise KeyError(f"模块 '{module}' 没有开启或者不能控制.")
        wait = list(ids if ids is not None else ((actions or {}).get(module) or {}))
        result = self.step(actions)
        first_rejected = result[1]["rejected"]
        steps = 1
        while True:
            _, info = result
            ready = set(info["ready"][module])
            if (
                info["done"]
                or all(i in ready for i in wait)
                or (max_steps is not None and steps >= max_steps)
            ):
                if steps > 1:
                    info["rejected"] = first_rejected
                return result
            result = self.step()
            steps += 1

    def _close_modules(self) -> None:
        errors = []
        try:
            for module in reversed(self.modules.values()):
                try:
                    module.close()
                except Exception as exc:
                    errors.append(exc)
        finally:
            self.modules = {}
        if errors:
            raise errors[0]

    def close(self) -> None:
        """关闭仿真. 可以再次 reset()"""
        try:
            self._close_modules()
        finally:
            try:
                self.process.close()
            finally:
                if self._event_dir is not None:
                    self._event_dir.cleanup()
                    self._event_dir = None
                    self.event_insertion = None

    def __enter__(self):
        return self

    def __exit__(self, *args) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:  # 解释器退出时 traci 可能已经被回收
            pass
