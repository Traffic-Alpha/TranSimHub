"""将事件列表转换为车道上的事件布局。随机生成和配置生成共用同一个 SUMO 路线写入器。"""

import json
import math
import random
from pathlib import Path

import sumolib

from tshub.scenario.events.routes import (
    DEFAULT_CATALOG,
    KINDS,
    MOVING,
    _jaywalk,
    _Layout,
    _maintenance,
    _roadworks,
    _widths,
    approach_distance,
    read_crossings,
    read_lengths,
    write_event_routes,
)

CRASHES = ("accident", "major_accident")


def _number(row, key, default=None):
    v = float(row[key] if default is None else row.get(key, default))
    if not math.isfinite(v) or v < 0:
        raise ValueError(f"Invalid {key}: {v}")
    return v


def _moving_plan(event, lane, vclass):
    """优先沿直行出口驶离。临停车提前驶入，急救车从配置位置开始通行。"""
    pos = event["pos"]
    links = [c for c in lane.getOutgoing() if c.getDirection() != "t" and c.getToLane().allows(vclass)]
    route = [event["edge"]]
    if links:
        route.append(min(links, key=lambda c: c.getDirection() != "s").getTo().getID())
    dwell = event["duration"] if event["kind"] == "temporary_stop" else 0
    start = max(0.0, pos - 26.0) if dwell else pos
    return dict(event, route=route, dwell=dwell, start=start)


def _crash_plan(event, row, lane, layout):
    """在每条占用车道放一对前后车。速度由 SUMO 控制，停车点决定最终车距。"""
    closed = len(event["lanes"])
    response = row.get("response", "none")
    mode = row.get("mode", "lead_brake")
    if mode not in ("lead_brake", "rear_accelerate"):
        raise ValueError(f"Unknown accident mode {mode}")
    accelerate = mode == "rear_accelerate"
    lead = _number(row, "lead_speed", 8 if accelerate else 11)
    follow = _number(row, "rear_speed", 6 if accelerate else lead)
    cruise = _number(row, "rear_target_speed", 15 if accelerate else follow)
    if min(lead, follow, cruise) <= 0 or max(lead, follow, cruise) > 20:
        raise ValueError("Accident speeds must be in (0, 20] m/s")
    if accelerate and cruise <= max(lead, follow):
        raise ValueError("rear_target_speed must exceed the initial speeds")
    gap = _number(row, "gap", 27 if accelerate else 5)
    approach = _number(row, "approach", 44)
    if approach <= 0 or gap <= 0:
        raise ValueError("approach and gap must be positive")
    event.update(
        mode=mode,
        lead_speed=lead,
        rear_speed=follow,
        rear_target_speed=cruise,
        approach=approach,
        gap=gap,
        speed_limit=lane.getSpeed(),
        response_delay=_number(row, "response_delay", 8),
    )
    # _rear 表示车尾受损的前车，后车车头停在距前车车尾 19 cm 处。
    for i in range(closed):
        lead_model, following_model = (
            ("crash_sedan_rear", "crash_hatchback") if not i else ("crash_compact_rear", "crash_sedan")
        )
        tail = layout.put(-2 * i, lead_model, i, 0.27)
        layout.put(tail - 0.19, following_model, i, -0.31)
    if response != "none":
        if event["duration"] <= event["response_delay"]:
            raise ValueError("response_delay must be shorter than duration")
        if response in ("medical", "full"):
            layout.put(-13, "emergency", closed - 1, -0.23)
            layout.put(-14 - layout.lengths["emergency"], "rescue_stretcher", closed - 1, 0.24)
        if response in ("police", "full"):
            layout.put(-26 if response == "full" and closed == 1 else -15, "police", 0, 0.25)


def _plan(row, net, crossings, lengths, widths):
    kind = row["type"]
    if kind not in KINDS:
        raise ValueError(f"Unknown event type {kind}")
    rng = random.Random(row.get("seed", 0))
    begin = _number(row, "begin", 0)
    duration = _number(row, "duration", 30)
    if duration <= 0:
        raise ValueError("duration must be positive")
    response = row.get("response", "none")
    if response not in ("none", "police", "medical", "full") or (response != "none" and kind not in CRASHES):
        raise ValueError(f"Invalid response for {kind}: {response}")
    event = dict(
        kind=kind, begin=begin, duration=duration, items=[], people=[], lanes=[], pos=0.0, depart=0.0
    )
    if kind == "jaywalk":
        c = crossings[row["crossing"]]
        return dict(event, edge=c["crossing"], tl=c["tl"], link=c["link"], walkers=_jaywalk(rng, c))

    lane = net.getLane(row["lane"])
    edge, first = lane.getEdge(), lane.getIndex()
    vclass = MOVING.get(kind, ("passenger", 0))[0]
    legal = [candidate.getIndex() for candidate in edge.getLanes() if candidate.allows(vclass)]
    closed = 2 if kind == "major_accident" else 1
    lanes = list(range(first, first + closed))
    if not set(lanes).issubset(legal):
        raise ValueError(f"Need {closed} adjacent lanes for {kind} starting at {lane.getID()}")
    pos = _number(row, "position")
    if pos >= lane.getLength():
        raise ValueError(f"position outside {lane.getID()}")
    event.update(edge=edge.getID(), lanes=lanes, pos=pos)
    if kind in MOVING:
        return _moving_plan(event, lane, vclass)

    layout = _Layout(lengths)
    side = 1 if first + closed in legal else -1
    if kind == "roadworks":
        _roadworks(rng, layout, 1)
        _maintenance(layout, first, 1, legal)
    elif kind == "breakdown":
        layout.put(0, "breakdown_sedan", lateral=-0.57)
    else:
        _crash_plan(event, row, lane, layout)
    # 布局中的相对位置换成实际车道坐标。校验出发时整个车身也在车道内。
    offsets = []
    for i, front, k in layout.items:
        target = round(pos + front, 2)
        item_lane = edge.getLane(first + i)
        travel = approach_distance(k, target, lengths[k], event)
        if target - travel < lengths[k] - 1e-6 or target > item_lane.getLength():
            raise ValueError(f"{k} does not fit in {item_lane.getID()} at {target}")
        clearance = max(0, (item_lane.getWidth() - widths.get(k, 2.1)) / 2 - 0.06)
        offsets.append(round(side * clearance * layout.lateral[i, front, k], 2))
        event["items"].append((first + i, target, k))
    return dict(event, lateral_m=offsets)


def load_events(path: str | Path) -> list[dict]:
    """显式导入独立事件库或录制回合导出的 JSON。"""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict) or not isinstance(data.get("events"), list):
        raise ValueError(f"{path}: expected an events list")
    return data["events"]


def configured_routes(net_file, rows: list[dict], output, catalog=DEFAULT_CATALOG):
    """生成指定事件的路线，begin 为绝对仿真秒。"""
    if not isinstance(rows, list):
        raise TypeError("Expected an event list")
    net = sumolib.net.readNet(str(net_file))
    lengths, widths = read_lengths(catalog), _widths(catalog)
    crossings = (
        {c["crossing"]: c for c in read_crossings(net_file)}
        if any(r.get("type") == "jaywalk" for r in rows)
        else {}
    )
    events = []
    for n, row in enumerate(rows):
        try:
            events.append(_plan(row, net, crossings, lengths, widths))
        except (KeyError, TypeError, ValueError, IndexError) as exc:
            raise ValueError(f"events[{n}]: {exc}") from exc
    write_event_routes(events, output, lengths, widths=widths)
    return events
