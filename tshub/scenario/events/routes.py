"""
@Author: WANG Maonan
@Date: 2026-11-19
@Description: 生成特殊交通事件 (事故、施工、故障、行人过街、临停和救护车通行) 的 SUMO 路线文件.
每个道具 (事故车、锥桶、警示牌、路障、停着的警车 / 救护车) 是一辆停在车道上的 SUMO 车辆:
  - 车道占用长度由交通参与者的尺寸决定。可以提供自定义尺寸清单。
  - 静态道具从 begin 起停在原地 (departPos = 停车位置, stop 持续到 end), 使用 departPosLat 在车道内横向错开。

  - temporary_stop 和 emergency_vehicle 是正常驶入的车辆，出发时间相对 begin 错开。
    temporary_stop 在路缘侧短停后驶离，emergency_vehicle 使用 SUMO 的紧急车辆通行逻辑。

  python -m tshub.scenario.events.routes NET.net.xml OUT.rou.xml --count 4 --seed 7 [--kinds accident roadworks]
LastEditTime: 2026-12-11
"""

import argparse
import json
import random
import xml.etree.ElementTree as ET
from pathlib import Path
from xml.sax.saxutils import quoteattr

import sumolib

from tshub.scenario.events.vehicle import EventVehicle

DEFAULT_CATALOG = None
_DIMENSIONS = json.loads(Path(__file__).with_name("dimensions.json").read_text(encoding="utf-8"))
DEFAULT_LENGTHS = {
    "asphalt_repair": 5.57,
    "rescue_stretcher": 1.97,
    "crash_sedan": 4.17,
    "crash_hatchback": 3.76,
    "crash_wagon": 3.83,
    "crash_wolf": 4.1,
    "crash_compact_rear": 3.0,
    "crash_sedan_rear": 4.09,
    "breakdown_sedan": 4.36,
    "breakdown_hatchback": 3.96,
    "breakdown_wagon": 4.38,
    "cone_a": 0.51,
    "cone_b": 0.45,
    "cone_c": 0.5,
    "drum": 0.97,
    "barrier_sawhorse": 0.36,
    "barrier_cone_bar": 0.9,
    "barrier_lamp_panel": 0.96,
    "barrier_aframe": 0.64,
    "roadworks_sign": 0.64,
    "warning_triangle": 0.32,
    "police": 4.4,
    "emergency": 5.5,
    "temporary_stop": 4.4,
    "emergency_vehicle": 5.5,
    "maintenance_left": 5.18,
    "maintenance_right": 5.18,
}

DEFAULT_KINDS = ("accident", "major_accident", "roadworks", "breakdown", "jaywalk")
# Class, speed cap in m/s. Keep the original sampling pool for existing seeded scenarios.
MOVING = {"temporary_stop": ("passenger", 16.7), "emergency_vehicle": ("emergency", 22.2)}
KINDS = DEFAULT_KINDS + tuple(MOVING)
CRASH_FRONT = ("crash_sedan", "crash_hatchback", "crash_wagon", "crash_wolf")
CRASH_REAR = ("crash_compact_rear", "crash_sedan_rear")
BREAKDOWNS = ("breakdown_sedan", "breakdown_hatchback", "breakdown_wagon")
CONES = ("cone_a", "cone_b", "cone_c")
BARRIERS = ("barrier_sawhorse", "barrier_cone_bar", "barrier_lamp_panel", "barrier_aframe")
MARGIN_M = 20.0
JAYWALK_SPEED = 2.2
JAYWALK_DEPART = (30.0, 600.0)
JAYWALK_APPROACH_M = 12.0
JAYWALK_MIN_M = 5.0
JAYWALK_CHAIN_M = 30.0
JAYWALK_GROUP = (1, 1, 1, 2, 2, 3)
JAYWALK_PARAM = "tshub.jaywalk"


class _Layout:
    """沿车道定位静态道具。 lateral 为可用半宽的比例，正数朝向相邻的通行车道。"""

    def __init__(self, lengths):
        self.lengths, self.items, self.people = lengths, [], []
        self.lateral = {}

    def walk(self, plan, kind="civilian", lane=0):
        self.people.append((lane, plan, kind))

    def put(self, front, kind, lane=0, lateral=0.0):
        item = (lane, front, kind)
        self.items.append(item)
        self.lateral[item] = lateral
        return front - self.lengths[kind]

    def span(self):
        return (min(f - self.lengths[k] for _, f, k in self.items), max(f for _, f, _ in self.items))

    def taper(self, cone, tail, lanes, count=6):
        # One continuous diagonal across the closed lanes. Mirror after choosing the open side.
        for lane in range(lanes):
            for k in range(count):
                remaining = (lanes - 1 - lane) * count + count - 1 - k
                self.put(tail - 3.4 * remaining, cone, lane, -0.96 + 1.92 * k / (count - 1))


def _rear_end(rng, layout):
    rear = rng.choice(CRASH_REAR)
    # Pair crushed corners, leaving a slight stagger between the two cars.
    front = rng.choice(
        ("crash_sedan", "crash_wolf") if rear == "crash_compact_rear" else ("crash_hatchback", "crash_wagon")
    )
    tail = layout.put(0.0, rear, lateral=0.29)
    return layout.put(tail - 0.19, front, lateral=-0.35)


def _accident(rng, layout, lanes):
    tail = (
        _rear_end(rng, layout)
        if rng.random() < 0.65
        else layout.put(0.0, rng.choice(CRASH_FRONT), lateral=-0.48)
    )
    if rng.random() < 0.65:
        tail = layout.put(tail - rng.uniform(4, 7), "police", lateral=0.36)
        layout.taper(rng.choice(CONES), tail - 2.8, 1, 5)
    else:
        layout.walk([(tail - 1.5, None)])
    layout.put(tail - 32.0, "warning_triangle", lateral=0.34)


def _major_accident(rng, layout, lanes):
    tail = _rear_end(rng, layout)
    # Leave a clear loading area behind the ambulance. On two lanes the team works
    # beside the collision, with the police car staggered upstream.
    lane = lanes - 1
    rear = 5.2 if lanes == 1 else 0.4
    layout.put(rear + layout.lengths["emergency"], "emergency", lane, -0.22)
    layout.put(rear - 1.1, "rescue_stretcher", lane, -0.15)
    front = tail - rng.uniform(3.7, 5.1)
    back = layout.put(front, "police", lane, 0.27)
    cone = rng.choice(CONES)
    if lanes > 1:
        layout.put(front + 3.0, cone, lane, 0.95)
        layout.put(front + 6.0, cone, lane, 0.95)
        layout.put(tail - 2.1, "drum", 0, -0.58)
    layout.taper(cone, back - 2.8, lanes, 5)


def _roadworks(rng, layout, lanes):
    # A short resurfacing job: advance warning, taper, shield vehicle, crew,
    # repair cut and a downstream end marker. Keep the working area clear.
    cone = rng.choice(CONES)
    length = rng.uniform(17.5, 21.5)
    layout.taper(cone, -4.0, lanes)
    layout.put(-15 - (6 * lanes - 1) * 3.4, "roadworks_sign", 0, -0.67)
    for lane in range(lanes):
        layout.put(0, rng.choice(BARRIERS), lane)
        layout.put(length, "drum", lane, 0.71)
        layout.put(14.2, "asphalt_repair", lane)
        layout.put(6.55, cone, lane, 0.92)
        layout.put(3.4, cone, lane, 0.92)
        layout.put(15.65, cone, lane, 0.92)


def _maintenance(layout, first, closed, lanes):
    """用养护车替换施工区入口处的路障。SUMO 车道编号从右往左递增。"""
    if first + closed in lanes:
        lane, truck = closed - 1, "maintenance_left"
    elif first - 1 in lanes:
        lane, truck = 0, "maintenance_right"
    else:
        return
    front = layout.lengths[truck] - 1.0
    layout.items = [
        (i, pos, kind)
        for i, pos, kind in layout.items
        if i != lane or pos < -1.0 or pos - layout.lengths[kind] >= front + 0.5
    ]
    layout.put(front, truck, lane, -0.18)


def _breakdown(rng, layout, lanes):
    tail = layout.put(0.0, rng.choice(BREAKDOWNS), lateral=-0.82)
    layout.put(tail - 30.0, "warning_triangle", lateral=0.53)
    layout.walk([(tail * 0.45, 0.0), (tail - 2.0, 10.0), (-0.5, None)])


def _widths(catalog=DEFAULT_CATALOG):
    """Use published prop widths for SUMO and cap lateral offsets on narrow lanes."""
    widths = {
        "asphalt_repair": 2.05,
        "rescue_stretcher": 0.68,
        "drum": 0.96,
        "roadworks_sign": 1.22,
        "warning_triangle": 0.46,
        **dict.fromkeys(CONES, 0.52),
    }
    if catalog is None:
        widths.update(_DIMENSIONS["widths"])
    elif Path(catalog).is_file():
        data = json.loads(Path(catalog).read_text(encoding="utf-8"))
        sizes = {a["id"]: a["dimensions_m"][1] for a in data["assets"]}
        for key, value in data["bindings"].items():
            if key.startswith("vehicle:") and isinstance(value, str):
                widths[key[8:]] = round(sizes[value], 2)
    return widths


TEMPLATES = dict(
    accident=_accident, major_accident=_major_accident, roadworks=_roadworks, breakdown=_breakdown
)


def read_crossings(net_file):
    """信号路口的人行横道: [dict(crossing, tl, link, sides=[(walkingarea, [人行道链, ...]), ...])]."""

    tls_junction_types = {"traffic_light", "traffic_light_right_on_red", "traffic_light_unregulated"}
    root = ET.parse(net_file).getroot()
    lengths, ends = {}, {}
    for e in root.iter("edge"):
        if not e.get("function"):
            first_lane = e.find("lane")
            edge_id = e.get("id")
            if not edge_id or first_lane is None or first_lane.get("length") is None:
                continue
            lengths[edge_id] = float(first_lane.get("length"))
            ends[edge_id] = (e.get("from"), e.get("to"))
    walkable = {
        e.get("id")
        for e in root.iter("edge")
        if not e.get("function") and any(lane.get("allow") == "pedestrian" for lane in e.iter("lane"))
    }
    tls = {j.get("id") for j in root.iter("junction") if j.get("type") in tls_junction_types}
    links, sides, areas = {}, {}, {}
    for c in root.iter("connection"):
        a, b = c.get("from"), c.get("to")
        if not a or not b:
            continue
        link_index = c.get("linkIndex")
        if a.startswith(":") and b.startswith(":") and c.get("tl") and link_index is not None:
            links[b] = (c.get("tl"), int(link_index), a)
        for w, x in ((a, b), (b, a)):
            if w.startswith(":") and w.rsplit("_", 1)[-1].startswith("w"):
                if x in walkable:
                    areas.setdefault(w, set()).add(x)
                elif x.startswith(":") and x.rsplit("_", 1)[-1].startswith("c"):
                    sides.setdefault(x, set()).add(w)
    edge_areas = {}
    for w, edges in areas.items():
        for e in edges:
            edge_areas.setdefault(e, set()).add(w)

    def chain(edge, node):
        out, total, prev = [], 0.0, node
        while edge and edge in ends and total < JAYWALK_CHAIN_M:
            toward_is_to = ends[edge][1] == prev
            out.append((edge, lengths[edge], toward_is_to))
            total += lengths[edge]
            nxt = ends[edge][0] if toward_is_to else ends[edge][1]
            if nxt in tls:
                break
            near = {e for w in edge_areas.get(edge, ()) if w[1:].rsplit("_", 1)[0] == nxt for e in areas[w]}
            near = sorted(e for e in near - {x for x, _, _ in out} if e in ends and node not in ends[e])
            same = [e for e in near if (ends[e][1] == nxt if toward_is_to else ends[e][0] == nxt)]
            prev, edge = nxt, (same or near or [None])[0]
        return out

    out = []
    for crossing, (tl, link, _) in sorted(links.items()):
        node = crossing[1:].rsplit("_", 1)[0]
        entry = []
        for w in sorted(sides.get(crossing, ())):
            chains = [chain(e, node) for e in sorted(areas.get(w, ())) if node in ends.get(e, ())]
            entry.append((w, [c for c in chains if sum(seg_len for _, seg_len, _ in c) >= JAYWALK_MIN_M]))
        if len(entry) == 2 and all(chains for _, chains in entry):
            out.append(dict(crossing=crossing, tl=tl, link=link, sides=entry))
    return out


def _along(chain, dist):
    done = 0.0
    for k, (_edge, length, toward_is_to) in enumerate(chain):
        if dist <= done + length or k == len(chain) - 1:
            r = min(max(dist - done, 0.1), length - 0.1) if length > 0.2 else length / 2
            return [e for e, _, _ in chain[: k + 1]], round(length - r if toward_is_to else r, 2)
        done += length


def _jaywalk(rng, crossing):
    start, end = crossing["sides"] if rng.random() < 0.5 else crossing["sides"][::-1]

    def pick(chains):
        long = [c for c in chains if sum(seg_len for _, seg_len, _ in c) >= JAYWALK_APPROACH_M]
        return rng.choice(long) if long else max(chains, key=lambda c: sum(seg_len for _, seg_len, _ in c))

    before, after = pick(start[1]), pick(end[1])
    people = []
    for k in range(rng.choice(JAYWALK_GROUP)):
        come, depart = _along(before, JAYWALK_APPROACH_M + rng.uniform(0, 3))
        go, arrival = _along(after, rng.uniform(5, 15))
        path = " ".join([*come[::-1], start[0], crossing["crossing"], end[0], *go])
        people.append((depart, path, arrival, round(k * rng.uniform(0.4, 1.2), 2)))
    return people


def read_lengths(catalog=DEFAULT_CATALOG):
    """每个类型的车长 m: 取自车辆尺寸清单; 清单不存在时用 DEFAULT_LENGTHS."""
    if catalog is None:
        return {**DEFAULT_LENGTHS, **_DIMENSIONS["lengths"]}
    if not Path(catalog).exists():
        return dict(DEFAULT_LENGTHS)
    data = json.loads(Path(catalog).read_text(encoding="utf-8"))
    sizes = {asset["id"]: asset["dimensions_m"][0] for asset in data["assets"]}
    out = dict(DEFAULT_LENGTHS)
    for binding, value in data.get("bindings", {}).items():
        if binding.startswith("vehicle:"):
            identity = value if isinstance(value, str) else value[0][0]
            out[binding[len("vehicle:") :]] = round(sizes[identity], 2)
    return out


def _moving_event(rng, edge, kind, *, lefthand=False):
    """Use a real lane connection when available, preferring a straight crossing."""
    vclass, _ = MOVING[kind]
    lanes = [lane for lane in edge.getLanes() if lane.allows(vclass) and lane.getLength() >= 70]
    if not lanes:
        return None
    if kind == "temporary_stop":
        lanes = lanes[-1:] if lefthand else lanes[:1]  # SUMO lane 0 is always the rightmost.
    links = [
        (lane, c)
        for lane in lanes
        for c in lane.getOutgoing()
        if c.getDirection() != "t" and c.getToLane().allows(vclass)
    ]
    route = [edge.getID()]
    if links:
        lane, link = rng.choice([pair for pair in links if pair[1].getDirection() == "s"] or links)
        route.append(link.getTo().getID())
    elif kind == "emergency_vehicle":
        return None
    else:
        lane = lanes[0]
    pos = round(rng.uniform(0.4, 0.65) * lane.getLength(), 2) if kind == "temporary_stop" else 0.0
    return dict(
        kind=kind,
        edge=edge.getID(),
        route=route,
        depart=round(rng.uniform(0, 30), 1),
        dwell=rng.randint(8, 20) if kind == "temporary_stop" else 0,
        lanes=[lane.getIndex()],
        pos=pos,
        items=[],
        people=[],
    )


def make_events(
    net_file, count, seed=0, kinds=DEFAULT_KINDS, lengths=None, *, maintenance=False, widths=None
):
    """在路网中随机放 count 个事件。maintenance=True 时施工区入口可放置带导向灯的养护车。"""

    lengths = lengths or read_lengths()
    widths = widths or _widths()
    rng = random.Random(seed)
    kinds = list(kinds)
    unknown = set(kinds) - set(KINDS)
    if unknown:
        raise ValueError(f"Unknown event types: {sorted(unknown)}")
    if not kinds:
        return []
    crossings = read_crossings(net_file) if "jaywalk" in kinds else []
    if "jaywalk" in kinds and not crossings:
        print(f"{net_file}: 没有信号控制的人行横道, 不生成 jaywalk")
        kinds = [k for k in kinds if k != "jaywalk"]
        if not kinds:
            return []
    net = sumolib.net.readNet(str(net_file))
    lefthand = False
    if "temporary_stop" in kinds:
        with open(net_file, "rb") as stream:
            root = next(ET.iterparse(stream, events=("start",)))[1]
            lefthand = root.get("lefthand") in ("true", "1")
    car_lanes = {
        e.getID(): [lane.getIndex() for lane in e.getLanes() if lane.allows("passenger")]
        for e in net.getEdges()
    }
    edges = [e for e in net.getEdges() if e.getFunction() != "internal" and len(car_lanes[e.getID()]) >= 2]
    moving_edges = [e for e in net.getEdges() if e.getFunction() != "internal" and car_lanes[e.getID()]]
    if not edges:
        kinds = [k for k in kinds if k == "jaywalk" or (k in MOVING and moving_edges)]
        if not kinds:
            return []
    used, events = set(), []
    for _ in range(count * 20):
        if len(events) == count:
            break
        kind = rng.choice(kinds)
        if kind == "jaywalk":
            crossing = rng.choice(crossings)
            if crossing["crossing"] in used:
                continue
            used.add(crossing["crossing"])
            events.append(
                dict(
                    kind=kind,
                    edge=crossing["crossing"],
                    tl=crossing["tl"],
                    link=crossing["link"],
                    depart=round(rng.uniform(*JAYWALK_DEPART), 1),
                    walkers=_jaywalk(rng, crossing),
                    lanes=[],
                    pos=0.0,
                    items=[],
                    people=[],
                )
            )
            continue
        if kind in MOVING:
            edge = rng.choice(moving_edges)
            if edge.getID() not in used:
                event = _moving_event(rng, edge, kind, lefthand=lefthand)
                if event:
                    used.add(edge.getID())
                    events.append(event)
            continue
        layout = _Layout(lengths)
        edge = rng.choice(edges)
        lanes = car_lanes[edge.getID()]
        closed = (
            2 if kind in ("roadworks", "major_accident") and len(lanes) >= 3 and rng.random() < 0.4 else 1
        )
        TEMPLATES[kind](rng, layout, closed)
        low, high = layout.span()
        room = edge.getLength() - 2 * MARGIN_M - (high - low)
        if edge.getID() in used or room <= 0 or closed >= len(lanes):
            continue
        starts = [i for i in lanes if i + closed - 1 in lanes]
        if not starts:
            continue
        first = rng.choice(starts)
        # Mirror both lane order and offsets if traffic has to merge right.
        side = 1 if first + closed in lanes else -1
        if side < 0:
            layout.lateral = {(closed - 1 - i, f, k): v for (i, f, k), v in layout.lateral.items()}
            layout.items = [(closed - 1 - i, f, k) for i, f, k in layout.items]
        if maintenance and kind == "roadworks":
            _maintenance(layout, first, closed, lanes)
        shift = MARGIN_M + rng.uniform(0, room) - low
        items = [(first + lane, round(front + shift, 2), k) for lane, front, k in layout.items]
        offsets = []
        for lane, front, k in layout.items:
            width = edge.getLane(first + lane).getWidth()
            clearance = max(0, (width - widths.get(k, 2.1)) / 2 - 0.06)
            offsets.append(round(side * clearance * layout.lateral[(lane, front, k)], 2))
        people = [
            (first + lane, [(round(pos + shift, 2), dwell) for pos, dwell in plan], k)
            for lane, plan, k in layout.people
        ]
        if any(lane not in lanes for lane, _, _ in items):
            continue
        used.add(edge.getID())
        events.append(
            dict(
                kind=kind,
                edge=edge.getID(),
                lanes=sorted({lane for lane, _, _ in items}),
                pos=round(shift, 2),
                items=items,
                lateral_m=offsets,
                people=people,
            )
        )
    return events


def _sanitize_xml_comment(text: str) -> str:
    while "--" in text:
        text = text.replace("--", "- -")
    if text.endswith("-"):
        text += " "
    return text


def approach_distance(kind, target, length, event):
    """从停车点向上游倒推出发位置。后车多预留初始净间距。"""
    if kind.startswith("crash_"):
        return event["approach"] + (0 if kind.endswith("_rear") else event["gap"])
    if kind.startswith("breakdown_"):
        return min(24, max(0, target - length))
    return 0


def _event_types(events, lengths, widths):
    """生成路线头和 vType 定义。在写出发记录前先注册所有车辆和行人类型。"""
    types = {k for e in events for _, _, k in e["items"]}
    types.update(e["kind"] for e in events if e["kind"] in MOVING)
    lines = ['<?xml version="1.0" encoding="UTF-8"?>', "<routes>"]
    if any(e.get("walkers") for e in events):
        lines.append(
            f'    <vType id="jaywalker" vClass="pedestrian" maxSpeed="{JAYWALK_SPEED}" speedDev="0.05" '
            f'jmDriveAfterRedTime="86400"/>'
        )
    for kind in sorted({k for e in events for _, _, k in e.get("people", [])}):
        lines.append(f'    <vType id={quoteattr(kind)} vClass="pedestrian"/>')
    has_approach = any("mode" in e for e in events)
    for kind in sorted(types):
        if kind in MOVING:
            vclass, speed = MOVING[kind]
            lane_choice = ' lcSpeedGain="0" lcKeepRight="0"' if kind == "emergency_vehicle" else ""
            lines.append(
                f'    <vType id="{kind}"{lane_choice} length="{lengths[kind]:.2f}" maxSpeed="{speed}" '
                f'vClass="{vclass}" speedDev="0">'
            )
            if kind == "emergency_vehicle":
                lines.append('        <param key="has.bluelight.device" value="true"/>')
            lines.append("    </vType>")
        else:
            behavior = ""
            if kind.startswith("crash_") and has_approach:
                # 限定事故车的跟车响应和制动，避免 SUMO 在触发时将其传送出场。
                braking = 9 if kind.endswith("_rear") else 26
                behavior = (
                    f' tau="0.15" sigma="0" accel="3.2" decel="{braking}" emergencyDecel="27"'
                    ' apparentDecel="6" lcSpeedGain="0" lcKeepRight="0"'
                )
            lines.append(
                f'    <vType id={quoteattr(kind)}{behavior} length="{lengths[kind]:.2f}" width="{widths.get(kind, 2.1):.2f}" minGap="0.1" maxSpeed="20" vClass="passenger"/>'
            )
    return lines


def _stopped_vehicles(event, n, start, window, lengths, comment):
    """按最终停车位置从前往后排车。配置事件允许驶入和延迟救援，随机场景直接摆放。"""
    configured = "begin" in event
    offsets = event.get("lateral_m", [0.0] * len(event["items"]))
    placed = zip(event["items"], offsets, strict=True)
    for k, ((lane, front, kind), lateral) in enumerate(sorted(placed, key=lambda i: -i[0][1])):
        depart = start
        distance = 0
        if configured:
            distance = approach_distance(kind, front, lengths[kind], event)
            if kind in ("police", "emergency", "rescue_stretcher"):
                depart += event["response_delay"]
        vehicle = EventVehicle(f"event{n}", k, kind, front if distance else None)
        speed = min(8, distance**0.5 * 2) if distance else 0
        attributes = "" if configured else ' insertionChecks="none"'
        # departSpeed 是出发瞬间的速度，speedFactor 决定后续跟车的期望速度。
        if kind.startswith("crash_") and "mode" in event:
            lead = kind.endswith("_rear")
            speed = event["lead_speed" if lead else "rear_speed"]
            cruising = event["lead_speed" if lead else "rear_target_speed"]
            attributes = f' speedFactor="{cruising / event["speed_limit"]:.7f}"'
        stop = (
            f'until="{start + window:.2f}"'
            if configured and event["kind"] != "roadworks"
            else f'duration="{window:.2f}"'
        )
        yield (
            depart,
            [
                comment,
                f'    <vehicle id="{vehicle.id}" type={quoteattr(kind)} depart="{depart:.2f}" departLane="{lane}" '
                f'departPos="{front - distance:.2f}" departPosLat="{lateral:.2f}" arrivalPos="{front:.2f}" departSpeed="{speed}"{attributes}>',
                f"        <route edges={quoteattr(event['edge'])}/>",
                f'        <stop lane={quoteattr(event["edge"] + "_" + str(lane))} endPos="{front:.2f}" {stop}/>',
                "    </vehicle>",
            ],
        )


def _departures(event, n, start, window, lengths):
    """每条记录返回出发时刻及对应 XML 行，统一交给写入器做跨事件排序。"""
    label = _sanitize_xml_comment(f"{event['kind']} on {event['edge']} lanes {event['lanes']}")
    comment = f"    <!-- {label} -->"
    if event["kind"] in MOVING:
        kind = event["kind"]
        lane = event["lanes"][0]
        depart = start + event["depart"] * min(1.0, window / 30.0)
        initial = f'departPos="{event["start"]:.2f}" ' if "start" in event else ""
        vehicle = [
            comment,
            f'    <vehicle id="event{n}_{kind}" type="{kind}" depart="{depart:.2f}" '
            f'departLane="{lane}" {initial}departSpeed="max">',
            f"        <route edges={quoteattr(' '.join(event['route']))}/>",
        ]
        if event["dwell"]:
            stop_lane = quoteattr(event["edge"] + "_" + str(lane))
            vehicle.append(
                f'        <stop lane={stop_lane} endPos="{event["pos"]:.2f}" duration="{event["dwell"]}"/>'
            )
        yield depart, vehicle + ["    </vehicle>"]
        return

    yield from _stopped_vehicles(event, n, start, window, lengths, comment)
    for k, (lane, plan, kind) in enumerate(event.get("people", [])):
        stop_lane = quoteattr(event["edge"] + "_" + str(lane))
        block = []
        block.append(
            f'    <person id="event{n}_person{k}" type={quoteattr(kind)} depart="{start:.2f}" departPos="{plan[0][0]:.2f}">'
        )
        for i, (pos, dwell) in enumerate(plan):
            if i:
                block.append(f'        <walk edges={quoteattr(event["edge"])} arrivalPos="{pos:.2f}"/>')
            duration = window if dwell is None else dwell
            if duration > 0:
                block.append(f'        <stop lane={stop_lane} endPos="{pos:.2f}" duration="{duration:.0f}"/>')
        yield start, block + ["    </person>"]
    for k, (pos, path, arrival, offset) in enumerate(event.get("walkers", ())):
        # 指定时间的过街事件保留行人间隔。随机事件的出发时间限制在场景时间窗内。
        depart = start + offset if "begin" in event else start + min(max(event["depart"] + offset, 0), window)
        yield (
            depart,
            [
                f'    <person id="event{n}_jaywalk{k}" type="jaywalker" depart="{depart:.2f}" departPos="{pos:.2f}">',
                f'        <param key="{JAYWALK_PARAM}.tl" value={quoteattr(event["tl"])}/>',
                f'        <param key="{JAYWALK_PARAM}.link" value="{event["link"]}"/>',
                f'        <param key="{JAYWALK_PARAM}.crossing" value={quoteattr(event["edge"])}/>',
                f'        <walk edges={quoteattr(path)} arrivalPos="{arrival:.2f}"/>',
                "    </person>",
            ],
        )


def write_event_routes(events, out_file, lengths=None, begin=0.0, end=86400.0, *, widths=None) -> Path:
    """写出 SUMO 路线。静态道具在 end 时撤除，动态车辆在时间窗内出发并行驶至路线终点。"""
    if end <= begin:
        raise ValueError(f"SIM: end ({end}) 必须大于 begin ({begin}).")
    lengths = lengths or read_lengths()

    widths = widths or _widths()
    lines = _event_types(events, lengths, widths)
    # 同一时刻保持配置顺序，行人和车辆按 SUMO 要求混排。
    scheduled = []
    for n, event in enumerate(events):
        start = event.get("begin", begin)
        window = event.get("duration", end - begin)
        scheduled.extend(_departures(event, n, start, window, lengths))
    for _, block in sorted(scheduled, key=lambda pair: pair[0]):
        lines.extend(block)
    lines.append("</routes>")
    out_path = Path(out_file)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return out_path


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("net", type=Path)
    parser.add_argument("out", type=Path, help="输出的 .rou.xml; 旁边另写同名 .json 记录事件")
    parser.add_argument("--count", type=int, default=3)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--kinds", nargs="+", choices=KINDS, default=list(DEFAULT_KINDS))
    parser.add_argument(
        "--maintenance", action="store_true", help="施工区入口放置养护车，箭头指向相邻可通行车道"
    )
    parser.add_argument("--begin", type=float, default=0.0)
    parser.add_argument("--end", type=float, default=86400.0)
    parser.add_argument("--catalog", type=Path, default=DEFAULT_CATALOG, help="自定义车辆尺寸清单 (JSON)")
    parser.add_argument("--config", type=Path, help="按 JSON 配置指定事件与时间、车道、位置")
    args = parser.parse_args()
    if args.config:
        # The CLI config reader uses the route builders.
        from tshub.scenario.events.config import configured_routes, load_events  # noqa: PLC0415

        configured_routes(args.net, load_events(args.config), args.out, args.catalog)
        return
    lengths = read_lengths(args.catalog)
    widths = _widths(args.catalog)
    events = make_events(
        args.net, args.count, args.seed, args.kinds, lengths, maintenance=args.maintenance, widths=widths
    )
    write_event_routes(events, args.out, lengths, args.begin, args.end, widths=widths)
    args.out.with_suffix(".json").write_text(json.dumps(events, indent=1), encoding="utf-8")
    for e in events:
        print(
            f"{e['kind']:15s} {e['edge']:24s} lanes {e['lanes']} pos {e['pos']:7.1f} items {len(e['items'])} "
            f"people {len(e['people']) + len(e.get('walkers', []))}"
        )


if __name__ == "__main__":
    main()
