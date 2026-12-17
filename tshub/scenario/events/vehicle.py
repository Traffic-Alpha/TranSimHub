"""SUMO 路线、实时订阅和 FCD 共用的事件车辆标识。

FCD 保留车辆 ID，但不包含路线里的 stop。需要驶入的车辆用厘米记录停车点，
和路线文件中保留两位小数的 endPos 一致。普通车辆及直接摆放的道具没有停车点。
"""

import re
from dataclasses import dataclass
from functools import lru_cache

# SUMO 停车时允许车头稍早于 endPos 停下。占位清理和模型切换使用相同容差。
STOP_TOLERANCE_M = 0.15
_PATTERN = re.compile(r"(event[0-9]+)_([0-9]+)_(?:to([0-9]+)_)?([a-z][a-z0-9_]*)")


@dataclass(frozen=True)
class EventVehicle:
    event: str
    slot: int
    kind: str
    target_m: float | None = None

    @property
    def id(self):
        target = "" if self.target_m is None else f"to{round(self.target_m * 100)}_"
        return f"{self.event}_{self.slot}_{target}{self.kind}"


@lru_cache(maxsize=1024)
def parse_event_vehicle(identity: str) -> EventVehicle | None:
    """只识别路线生成器写出的带序号的车辆，正常通行的特种车没有现场角色。"""
    match = _PATTERN.fullmatch(identity)
    if not match:
        return None
    event, slot, cm, kind = match.groups()
    return EventVehicle(event, int(slot), kind, int(cm) / 100 if cm else None)
