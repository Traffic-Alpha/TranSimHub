"""Record simulation state, decisions and accepted actions for each episode."""

import json
from base64 import b64encode
from dataclasses import fields, is_dataclass
from pathlib import Path

import numpy as np


def _encode(value):
    if is_dataclass(value):
        return {"__type__": type(value).__name__, **{f.name: getattr(value, f.name) for f in fields(value)}}
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (bytes, bytearray)):
        return {"__bytes__": b64encode(value).decode("ascii")}
    if isinstance(value, Path):
        return str(value)
    raise TypeError(f"Unsupported recording value {type(value).__name__}")


class Recorder:
    """Write one directory per reset, preserving prior episodes and all requested actions."""

    def __init__(self, output, *, metadata=None):
        self.output = Path(output)
        self.metadata = json.loads(json.dumps(dict(metadata or {}), default=_encode))
        self.episode = None
        self.directory = None
        self._steps = None
        self._index = 0

    @classmethod
    def from_scenario(cls, scene):
        """YAML 里的相对输出目录以配置文件为基准，直到 reset 才创建。"""
        options = dict(scene.record)
        output = options.pop("output", None)
        if not isinstance(output, str) or not output.strip():
            raise ValueError(f"{scene.source}: record.output must be a path")
        try:
            return cls((scene.root / output).resolve(), **options)
        except (ValueError, TypeError) as exc:
            raise ValueError(f"{scene.source}: record: {exc}") from exc

    def start(self, scenario, settings, info, step_length):
        self.close()
        self.output.mkdir(parents=True, exist_ok=True)
        while True:
            self._index += 1
            self.directory = self.output / f"episode_{self._index:06d}"
            try:
                self.directory.mkdir()
                break
            except FileExistsError:
                continue
        # Keep the shared episode schema readable in both editions.
        (self.directory / "frames.jsonl").touch(exist_ok=False)
        self.episode = dict(
            schema="tshub.episode.v1",
            frames="frames.jsonl",
            frame_count=0,
            scenario=scenario.name,
            scene_file=str(scenario.source),
            config=str(scenario.config),
            seed=info["seed"],
            steps="steps.jsonl",
            step_count=0,
            begin_time=info["time"],
            step_length=step_length,
            end_time=settings.end_time,
            metadata=self.metadata,
        )
        self._write_manifest()
        self._steps = (self.directory / "steps.jsonl").open("x", encoding="utf-8")

    def write_step(self, obs, info, actions):
        rejected = info["rejected"]
        accepted = {
            name: {
                key: value
                for key, value in commands.items()
                if key not in rejected[name] and value is not None
            }
            for name, commands in (actions or {}).items()
            if commands
        }
        accepted = {k: v for k, v in accepted.items() if v}
        record = dict(
            tick=info["step"],
            time_s=info["time"],
            state=obs,
            info=info,
            actions=actions,
            accepted=accepted,
            input_tick=info["step"] - 1 if actions is not None else None,
        )
        if self._steps is None or self.episode is None:
            raise RuntimeError("No recording in progress")
        self._steps.write(json.dumps(record, default=_encode, ensure_ascii=False) + "\n")
        self.episode["step_count"] = info["step"]

    def _write_manifest(self):
        if self.directory is not None and self.episode is not None:
            (self.directory / "manifest.json").write_text(
                json.dumps(self.episode, indent=2), encoding="utf-8"
            )

    def close(self):
        try:
            if self._steps is not None:
                self._steps.close()
                self._steps = None
        finally:
            self._write_manifest()
            self.episode = None
