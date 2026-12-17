"""
@Author: WANG Maonan
@Date: 2023-08-31 14:16:34
@Description: 写出 SUMO 车辆与行人 .trip.xml 文件 (<vType> + <flow> / <personFlow>).
+ flow 的 key 可为进口 edge ('E1') 或 OD 对 (('E1', 'E5'), 写出 to 属性);
+ 小数部分累积到下一个时间段: n_k = floor(x_k + r_{k-1}), 避免低流量被直接取整为 0;
+ 车辆类型按 veh_type 的 probability 抽样 (由 seed 复现), 输出按 begin 排序.
LastEditTime: 2026-12-11
"""

import logging
import math
import random
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any
from xml.sax.saxutils import quoteattr

import sumolib

logger = logging.getLogger(__name__)

EdgePair = tuple[str, str]
FlowKey = str | EdgePair


def edge_pair(key: EdgePair) -> EdgePair:
    """路段 ID 可能包含下划线，起点和终点始终单独传递。"""
    if not isinstance(key, tuple) or len(key) != 2 or not all(isinstance(edge, str) and edge for edge in key):
        raise ValueError(f"Expected (from_edge, to_edge), got {key!r}")
    return key


KNOWN_VTYPE_ATTRS = {"color", "length", "tau", "maxSpeed"}
NUMERIC_VTYPE_ATTRS = {"length", "tau", "maxSpeed"}
IGNORE_VTYPE_ATTRS = {"probability"}
DEFAULT_VTYPE_ATTRS = {"color": "yellow", "length": 5, "tau": 1, "maxSpeed": 17}
VTYPE_DOC_URL = "https://sumo.dlr.de/docs/Definition_of_Vehicles%2C_Vehicle_Types%2C_and_Routes.html#available_vtype_attributes"


def normalize_weights(weights: Mapping[str, float]) -> dict[str, float]:
    """将非负权重字典归一化为概率分布 (和为 1; 全为 0 时返回均匀分布)."""
    if any(v < 0 for v in weights.values()):
        raise ValueError(f"SIM: 概率/权重不能包含负数: {dict(weights)}")
    total = sum(weights.values())
    if total == 0:
        return {k: 1.0 / len(weights) for k in weights} if weights else {}
    return {k: v / total for k, v in weights.items()}


def _format_vtypes(veh_types: Mapping[str, Mapping[str, Any]]) -> list[str]:
    lines: list[str] = []
    for vtype_id, raw_info in veh_types.items():
        info = dict(raw_info)
        if "speed" in info:
            if "maxSpeed" not in info:
                logger.warning(
                    f"SIM: vType '{vtype_id}' 使用了已废弃属性 'speed', 已自动映射为 SUMO 规范属性 'maxSpeed'."
                )
                info["maxSpeed"] = info.pop("speed")
            else:
                logger.warning(
                    f"SIM: vType '{vtype_id}' 同时提供了 'speed' 和 'maxSpeed', 已忽略废弃的 'speed'."
                )
                info.pop("speed")

        attrs: list[str] = []
        for key, value in {**DEFAULT_VTYPE_ATTRS, **info}.items():
            if key in IGNORE_VTYPE_ATTRS:
                continue
            if key not in KNOWN_VTYPE_ATTRS:
                logger.warning(
                    f"SIM: '{key}' is not a known attribute. Check the documentation for valid attributes. {VTYPE_DOC_URL}."
                )
            formatted = float(value) if key in NUMERIC_VTYPE_ATTRS else value
            attrs.append(f"{key}={quoteattr(str(formatted))}")
        lines.append(f"    <vType id={quoteattr(vtype_id)} {' '.join(attrs)}/>")
    return lines


def write_trips(
    intervals: Sequence[float],
    flow_per_minute: Mapping[FlowKey, Sequence[float]],
    veh_type: Mapping[str, Mapping[str, Any]],
    output_file: str | Path = "testflow.trip.xml",
    seed: int = 777,
) -> Path:
    """根据时间段、车流量与车型配置写出 SUMO ``.trip.xml`` 文件, 返回生成路径."""
    iv = list(intervals)
    if not veh_type:
        raise ValueError("SIM: veh_type 不能为空。")
    if any(m <= 0 for m in iv):
        raise ValueError(f"SIM: intervals 必须全部大于 0, 当前为 {iv}.")
    for key, per_minute in flow_per_minute.items():
        if len(per_minute) != len(iv):
            raise ValueError(
                f"SIM: flow_per_minute[{key!r}] 长度 ({len(per_minute)}) 与 intervals 长度 ({len(iv)}) 不一致。"
            )
        if any(f < 0 for f in per_minute):
            raise ValueError(f"SIM: flow_per_minute[{key!r}] 不能包含负流量。")

    rng = random.Random(seed)
    probabilities = normalize_weights({k: v.get("probability", 0.1) for k, v in veh_type.items()})
    types, weights = list(probabilities), list(probabilities.values())

    starts: list[float] = []
    elapsed = 0.0
    for minutes in iv:
        starts.append(elapsed)
        elapsed += 60.0 * minutes

    flows: list[tuple[float, str]] = []
    for index, (key, per_minute) in enumerate(flow_per_minute.items()):
        origin, destination = (key, None) if isinstance(key, str) else edge_pair(key)
        name = f"flow_{index}"
        carry = 0.0
        for i, (flow, minutes) in enumerate(zip(per_minute, iv)):
            total = flow * minutes + carry
            count = math.floor(total + 1e-9)
            carry = total - count
            if count == 0:
                continue
            counts = dict.fromkeys(types, 0)
            for vt in rng.choices(types, weights=weights, k=count):
                counts[vt] += 1
            begin, end = starts[i], starts[i] + 60.0 * minutes
            to_attr = "" if destination is None else f" to={quoteattr(destination)}"
            for vt, number in counts.items():
                if number <= 0:
                    continue
                flows.append(
                    (
                        begin,
                        f'    <flow id={quoteattr(f"{name}__{i}__{vt}")} begin="{begin:g}" '
                        f'end="{end:g}" from={quoteattr(origin)}{to_attr} number="{number}" '
                        f"type={quoteattr(vt)}/>",
                    )
                )
    flows.sort(key=lambda item: item[0])

    path = Path(output_file)
    path.parent.mkdir(parents=True, exist_ok=True)
    content = (
        "\n".join(["<routes>", *_format_vtypes(veh_type), *(xml for _, xml in flows), "</routes>"]) + "\n"
    )
    path.write_text(content, encoding="utf-8")
    logger.info(f"SIM: Trip 文件写入成功 ({len(flows)} flows), {path}.")
    return path


def write_person_trips(
    intervals: Sequence[float],
    walk_flow_per_minute: Mapping[EdgePair, Sequence[float]],
    output_file: str | Path = "_person.trip.xml",
) -> Path:
    """根据分段行人流量写出 SUMO 行人 ``.trip.xml`` (``<personFlow>``), 返回生成路径."""
    iv = list(intervals)
    if any(m <= 0 for m in iv):
        raise ValueError(f"SIM: intervals 必须全部大于 0, 当前为 {iv}.")
    parsed: list[tuple[str, str, str, Sequence[float]]] = []
    for index, (key, numbers) in enumerate(walk_flow_per_minute.items()):
        from_edge, to_edge = edge_pair(key)
        flow_id = f"walk_{index}"
        if len(numbers) != len(iv):
            raise ValueError(
                f"SIM: walk_flow_per_minute[{key!r}] 长度 ({len(numbers)}) 与 intervals 长度 ({len(iv)}) 不一致。"
            )
        if any(v < 0 for v in numbers):
            raise ValueError(f"SIM: walk_flow_per_minute[{key!r}] 不能包含负值。")
        parsed.append((flow_id, from_edge, to_edge, numbers))

    doc = sumolib.xml.create_document("routes")
    total_seconds = 0.0
    carry = {flow_id: 0.0 for flow_id, *_ in parsed}
    for i, minutes in enumerate(iv):
        begin_s = total_seconds
        end_s = begin_s + minutes * 60.0
        total_seconds = end_s
        for flow_id, from_edge, to_edge, numbers in parsed:
            total = numbers[i] * minutes + carry[flow_id]
            count = math.floor(total + 1e-9)
            carry[flow_id] = total - count
            if count == 0:
                continue
            pf = doc.addChild("personFlow")
            pf.setAttribute("id", f"{flow_id}_{i}")
            pf.setAttribute("begin", f"{begin_s:g}")
            pf.setAttribute("end", f"{end_s:g}")
            pf.setAttribute("number", str(count))
            walk = pf.addChild("walk")
            walk.setAttribute("from", from_edge)
            walk.setAttribute("to", to_edge)

    path = Path(output_file)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(doc.toXML(), encoding="utf-8")
    logger.debug(f"SIM: Person Trip 文件写入成功, {path}.")
    return path
