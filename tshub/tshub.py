"""
@Author: WANG Maonan
@Date: 2026-12-15 14:16:00
@Description: 空地联合仿真的统一入口。

TSHub 管理从创建任务、重置回合到释放资源的整个生命周期。
执行动作、推进时钟、读取各模块状态的代码在 tshub/sim/simulation.py。
这里的 reset 和 step 都把结果交给 _publish，以便按需记录交互。
@LastEditTime: 2026-12-15 21:12:43
@LastEditors: WANG Maonan
"""

from collections.abc import Mapping
from pathlib import Path
from typing import Any, Literal

from tshub.data import Recorder
from tshub.scenario import Scenario
from tshub.sim import (
    AircraftConfig,
    PersonConfig,
    SumoConfig,
    TrafficLightConfig,
    V2XConfig,
    VehicleConfig,
)
from tshub.sim.settings import SimulationSettings
from tshub.sim.simulation import Simulation


class TSHub(Simulation):
    """在同一时钟下运行场景中启用的模块。

    例如 vehicle=True 开启车辆观测，traffic_light=True 使用默认信号灯控制配置。
    需要调整决策间隔时可传入 TrafficLightConfig，飞行器则按 ID 分别配置。

    任务代码根据 obs 和 info["ready"] 决定动作。TSHub 返回下一时刻的观测和
    运行信息，奖励和策略由任务代码定义。退出 with 时会关闭仿真和录制。
    """

    def __init__(
        self,
        scenario: Scenario | str | Path,
        *,
        vehicle: VehicleConfig | bool | None = None,
        person: PersonConfig | bool | None = None,
        aircraft: Mapping[str, AircraftConfig | dict[str, Any]] | None = None,
        traffic_light: TrafficLightConfig | bool | None = None,
        lane: bool | None = None,
        edge: bool | None = None,
        v2x: V2XConfig | bool | None = None,
        step_length: float | None = None,
        begin_time: float | None = None,
        seed: int | None = None,
        end_time: float | None = None,
        sumo: SumoConfig | None = None,
        events: list[dict] | None = None,
        recorder: Recorder | Literal[False] | None = None,
    ):
        # 只从显式指定的场景文件读取资源。sumo 仅调整本次运行的参数。
        if isinstance(scenario, (str, Path)):
            scenario = Scenario.load(scenario)
        if not isinstance(scenario, Scenario):
            raise TypeError("Pass a Scenario or a *.tshub.yaml file")
        if events is not None:
            scenario = scenario.with_events(events)
        settings = SimulationSettings.resolve(
            scenario, step_length=step_length, begin_time=begin_time, end_time=end_time, seed=seed
        )
        if recorder is None and scenario.record:
            recorder = Recorder.from_scenario(scenario)
        elif recorder is False:
            recorder = None
        elif recorder is not None and not isinstance(recorder, Recorder):
            raise TypeError("recorder must be a Recorder or False")

        # 先初始化清理资源时要用到的属性，构造中途失败也可以调用 close()。
        self.recorder = recorder

        # Simulation 保存模块配置并创建时钟。直到 reset() 才启动仿真、连接各模块。
        super().__init__(
            scenario,
            SumoConfig() if sumo is None else sumo,
            settings,
            vehicle=vehicle,
            traffic_light=traffic_light,
            aircraft=aircraft,
            person=person,
            lane=lane,
            edge=edge,
            v2x=v2x,
        )
        self.network = scenario.network

    def reset(self, seed=None, options=None):
        """开始新回合，返回初始状态 obs 和运行信息 info。

        info["step"] 从 0 开始，info["time"] 是仿真时间（秒）。
        使用 Recorder 时，每次 reset 都创建独立的回合目录。
        """
        recorder = self.recorder
        # 先获取初始状态和实际使用的随机种子，再据此创建本回合的录制文件。
        obs, info = super().reset(seed=seed, options=options)
        try:
            if recorder is not None:
                recorder.start(self.scenario, self.settings, info, self.clock.step_s)
                if self.event_insertion is not None:
                    self.event_insertion.record_to(recorder.directory, self.scenario.events)
            # 第 0 步还没有输入动作。后续空步则用 {} 表示本步没有提交新指令。
            return self._publish(obs, info, None)
        except BaseException:
            self.close()
            raise

    def step(self, actions=None):
        """提交当前决策，推进一个仿真步，返回新的 (obs, info)。

        actions 按模块名和对象 ID 组织，例如 {"traffic_light": {"J1": 1}}。
        调用前看 info["ready"] 决定给谁发指令。返回后看 info["rejected"]
        了解本步哪些对象未执行指令，再看新的 ready 和 done 决定下一步。
        只想在指定对象可决策时返回，可用继承自 Simulation 的 step_until_ready。
        """
        # Simulation.step 先校验并执行动作，再推进所有模块，最后读取新状态。
        obs, info = super().step(actions)
        try:
            return self._publish(obs, info, actions or {})
        except BaseException:
            self.close()
            raise

    def _publish(self, obs, info, actions):
        if self.recorder is not None:
            self.recorder.write_step(obs, info, actions)
        return obs, info

    def close(self):
        try:
            super().close()
        finally:
            if self.recorder is not None:
                self.recorder.close()
