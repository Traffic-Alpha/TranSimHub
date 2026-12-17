"""把任务 YAML 转为已有的仿真配置。每次创建任务都使用独立的配置对象。"""

from collections.abc import Mapping
from copy import deepcopy
from dataclasses import dataclass
from math import isfinite

from tshub.sim.config import (
    DEFAULT_END_TIME,
    AircraftConfig,
    PersonSpawn,
    Spawn,
)
from tshub.sim.seeding import SEED_MAX


@dataclass(frozen=True)
class SimulationSettings:
    """本次任务生效的时间与种子。开始时刻和步长可沿用交通方案。"""

    begin_time: float | None = None
    end_time: float = DEFAULT_END_TIME
    step_length: float | None = None
    seed: int | None = None

    @classmethod
    def resolve(cls, scene, **overrides):
        options = dict(scene.simulation)
        options.update({k: v for k, v in overrides.items() if v is not None})
        for name, value in options.items():
            if type(value) not in (int, float) or not isfinite(value):
                raise ValueError(f"{scene.source}: simulation.{name} must be a finite number")
        settings = cls(**options)
        if settings.step_length is not None and round(settings.step_length * 1000) < 1:
            raise ValueError(f"{scene.source}: simulation.step_length must be at least 0.001 s")
        begin = settings.begin_time or 0
        if begin < 0 or settings.end_time <= begin:
            raise ValueError(f"{scene.source}: simulation requires 0 <= begin_time < end_time")
        seed = settings.seed
        if seed is not None and (type(seed) is not int or not 0 <= seed < SEED_MAX):
            raise ValueError(f"{scene.source}: simulation.seed must be an integer in [0, {SEED_MAX})")
        return settings


def road_enabled(scene, key, explicit):
    value = scene.modules.get(key, False) if explicit is None else explicit
    if not isinstance(value, bool):
        raise ValueError(f"{scene.source}: modules.{key} must be a boolean")
    return value


def module_config(scene, key, explicit, config_type):
    """Python 传入 False 可关闭 YAML 中启用的模块，传配置对象则整体替换。"""
    value = scene.modules.get(key) if explicit is None else explicit
    if value is None or value is False:
        return None
    if value is True:
        return config_type()
    if explicit is not None:
        if not isinstance(explicit, config_type):
            raise TypeError(f"{key} requires a boolean or {config_type.__name__}")
        return explicit
    if not isinstance(value, dict):
        raise ValueError(f"{scene.source}: modules.{key} must be a boolean or mapping")
    options = deepcopy(value)
    try:
        if key in ("vehicle", "person") and options.get("spawn") is not None:
            spawn_type = Spawn if key == "vehicle" else PersonSpawn
            if not isinstance(options["spawn"], dict):
                raise ValueError("spawn must map IDs to settings")
            options["spawn"] = {name: spawn_type(**spec) for name, spec in options["spawn"].items()}
        if key == "v2x" and options.get("periodic"):
            raise ValueError("periodic callbacks require a Python V2XConfig")
        return config_type(**options)
    except (ValueError, TypeError) as exc:
        raise ValueError(f"{scene.source}: modules.{key}: {exc}") from exc


def aircraft_configs(scene, explicit):
    aircraft = scene.aircraft if explicit is None else explicit
    if not isinstance(aircraft, Mapping):
        raise TypeError("aircraft must map IDs to aircraft settings")
    fleet = {}
    for name, spec in aircraft.items():
        if isinstance(spec, AircraftConfig):
            fleet[name] = spec
            continue
        try:
            if not isinstance(spec, dict) or "position" not in spec:
                raise ValueError("position is required")
            options = deepcopy(spec)
            if explicit is None and options.get("custom_update_cover_radius") is not None:
                raise ValueError("custom_update_cover_radius requires a Python callback")
            for field in ("position", "color"):
                if field in options:
                    options[field] = tuple(options[field])
            fleet[name] = AircraftConfig(**options)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{scene.source}: aircraft.{name}: {exc}") from exc
    return fleet or None
