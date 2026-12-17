"""Read an explicit TSHub scene description without starting the simulator."""

from dataclasses import dataclass, field, replace
from functools import cached_property
from pathlib import Path
from xml.etree import ElementTree

import yaml

from tshub.scenario.network import NetworkConfig, RoadNetwork

_SECTIONS = {"ground", "simulation", "modules", "aircraft", "record"}
_MODULES = {"vehicle", "person", "traffic_light", "lane", "edge", "v2x"}


def _resource(root: Path, value, key: str) -> Path | None:
    if value is None:
        return None
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{root}: {key} must be a path or null")
    return (root / value).resolve()


def _events(value, source: Path) -> list[dict]:
    if value is None:
        return []
    if not isinstance(value, list) or not all(
        isinstance(row, dict) and isinstance(row.get("type"), str) for row in value
    ):
        raise ValueError(f"{source}: events must be a list of mappings with a type")
    return value


def _section(data: dict, key: str, path: Path, allowed: set[str] | None = None) -> dict:
    value = data.get(key)
    if value is None:
        return {}
    if not isinstance(value, dict) or not all(isinstance(k, str) for k in value):
        raise ValueError(f"{path}: {key} must be a mapping with string keys or null")
    if allowed is not None and (unknown := value.keys() - allowed):
        raise ValueError(f"{path}: unknown {key}.{sorted(unknown)[0]}")
    return value


@dataclass(frozen=True)
class Scenario:
    """场景入口和选定的交通方案。所有资源路径都相对于各自的配置文件。"""

    source: Path
    name: str
    config: Path
    events: list[dict] = field(default_factory=list)
    network_config: NetworkConfig = field(default_factory=NetworkConfig)
    simulation: dict = field(default_factory=dict)
    modules: dict = field(default_factory=dict)
    aircraft: dict = field(default_factory=dict)
    record: dict = field(default_factory=dict)

    @staticmethod
    def is_task_file(path: Path) -> bool:
        """Recognize a default entry or a named task without scanning a directory."""
        return path.name == "tshub.yaml" or path.name.endswith(".tshub.yaml")

    @classmethod
    def load(cls, source: str | Path) -> "Scenario":
        """从 tshub.yaml 或 <任务名>.tshub.yaml 读取任务，地面交通资源由 ground.config 指定。"""
        path = Path(source).expanduser().resolve()
        if not cls.is_task_file(path) or path.is_dir():
            raise ValueError(f"Expected tshub.yaml or a named *.tshub.yaml file, got {path}")
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        if not isinstance(data, dict) or str(data.get("version")) != "3.0":
            raise ValueError(f"{path}: expected version '3.0'")
        allowed = _SECTIONS | {"version", "name", "events"}
        if unknown := data.keys() - allowed:
            raise ValueError(f"{path}: unknown field {next(iter(unknown))!r}")
        name = data.get("name")
        if not isinstance(name, str) or not name.strip():
            raise ValueError(f"{path}: expected a scene name")
        ground = _section(data, "ground", path, {"config", "network"})
        if not isinstance(ground.get("config"), str) or not ground["config"]:
            raise ValueError(f"{path}: ground.config must specify a .sumocfg file")
        selected = (path.parent / ground["config"]).resolve()
        if selected.suffix != ".sumocfg":
            raise ValueError(f"{path}: expected a .sumocfg file, got {selected}")
        if not selected.is_file():
            raise FileNotFoundError(selected)

        simulation = _section(data, "simulation", path, {"step_length", "begin_time", "end_time", "seed"})
        modules = _section(data, "modules", path, _MODULES)
        # 内部车道只配置一次，静态拓扑和实时观测共用同一组 ID。
        network = _section(ground, "network", path, {"poly_file", "osm_file", "with_internal"})
        internal = network.get("with_internal", False)
        if not isinstance(internal, bool):
            raise ValueError(f"{path}: ground.network.with_internal must be a boolean")
        files = {}
        for key in ("poly_file", "osm_file"):
            resource = _resource(path.parent, network.get(key), f"ground.network.{key}")
            if resource is not None:
                files[key] = str(resource)

        return cls(
            source=path,
            name=name,
            config=selected,
            events=_events(data.get("events"), path),
            network_config=NetworkConfig(with_internal=internal, **files),
            simulation=simulation,
            modules=modules,
            aircraft=_section(data, "aircraft", path),
            record=_section(data, "record", path, {"output", "metadata"}),
        )

    def with_events(self, events: list[dict]) -> "Scenario":
        """替换本次任务的事件列表。空列表表示关闭事件。"""
        return replace(self, events=_events(events, self.source))

    @property
    def root(self) -> Path:
        return self.source.parent

    @cached_property
    def _inputs(self) -> dict[str, tuple[Path, ...]]:
        # 文件路径相对于交通方案。临时路线和统计输出只在启动时追加。
        inputs = ElementTree.parse(self.config).find("input")
        if inputs is None:
            raise ValueError(f"Missing input in {self.config}")
        return {
            entry.tag: tuple(
                (self.config.parent / item.strip()).resolve()
                for item in entry.get("value", "").split(",")
                if item.strip()
            )
            for entry in inputs
            if entry.tag in {"net-file", "route-files", "additional-files"}
        }

    @property
    def net_file(self) -> Path:
        net = self._inputs.get("net-file", ())
        if len(net) != 1:
            raise ValueError(f"Expected one net-file in {self.config}")
        return net[0]

    @property
    def routes(self) -> tuple[Path, ...]:
        return self._inputs.get("route-files", ())

    @property
    def additional_files(self) -> tuple[Path, ...]:
        return self._inputs.get("additional-files", ())

    @cached_property
    def network(self) -> RoadNetwork:
        return RoadNetwork.from_config(str(self.net_file), self.network_config)
