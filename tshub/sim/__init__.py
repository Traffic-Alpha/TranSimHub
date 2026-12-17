"""同步仿真模块与配置。

BaseModule 提供统一的步进和观测接口。DynamicModule 在此基础上管理每步加入或离开的对象。
车辆和行人继承 DynamicModule，飞行器与信号灯直接继承 BaseModule。
"""

from tshub.sim.base_module import BaseModule
from tshub.sim.clock import SimClock
from tshub.sim.config import (
    AircraftConfig,
    PersonConfig,
    PersonSpawn,
    Spawn,
    SumoConfig,
    SumoOutputs,
    TrafficLightConfig,
    V2XConfig,
    VehicleConfig,
)
from tshub.sim.dynamic_module import DynamicModule, Release
from tshub.sim.seeding import derive_seed, seeded_random

__all__ = [
    "AircraftConfig",
    "BaseModule",
    "DynamicModule",
    "PersonConfig",
    "PersonSpawn",
    "Release",
    "SimClock",
    "Spawn",
    "SumoConfig",
    "SumoOutputs",
    "TrafficLightConfig",
    "V2XConfig",
    "VehicleConfig",
    "derive_seed",
    "seeded_random",
]
