"""
@Author: WANG Maonan
@Date: 2023-08-31 18:10:42
@Description: 一步写出 SUMO 转向比定义文件 (.turndefs.xml).
+ 直接在内存中从 .net.xml 读取普通道路连接并计算默认均匀车道权重;
+ 叠加用户指定的 turn_ratios (未指定出口按剩余概率均分), 一次写出完整 XML, 不再先写盘再读盘覆写.
LastEditTime: 2026-12-11
"""

import logging
from collections.abc import Mapping, Sequence
from pathlib import Path

import numpy as np
import sumolib

from tshub.scenario.demand.trips import EdgePair, edge_pair

logger = logging.getLogger(__name__)


def _default_turn_weights(net: sumolib.net.Net) -> dict[str, dict[str, float]]:
    """按车道均匀分配计算每条普通 edge 到各出口 edge 的默认转向概率 (归一化到和为 1)."""
    weights: dict[str, dict[str, float]] = {}
    for edge in net.getEdges():
        if edge.isSpecial():
            continue
        lane_dests: list[set] = []
        for lane in edge.getLanes():
            dests = {conn.getTo().getID() for conn in lane.getOutgoing() if not conn.getTo().isSpecial()}
            if dests:
                lane_dests.append(dests)
        if not lane_dests:
            continue
        lane_share = 1.0 / len(lane_dests)
        edge_weights: dict[str, float] = {}
        for dests in lane_dests:
            share = lane_share / len(dests)
            for dst in dests:
                edge_weights[dst] = edge_weights.get(dst, 0.0) + share
        weights[edge.getID()] = edge_weights
    return weights


def _resolve_overrides(
    default_weights: Mapping[str, Mapping[str, float]],
    turn_ratios: Mapping[EdgePair, Sequence[float]],
    n_intervals: int,
) -> dict[str, dict[str, np.ndarray]]:
    """展开用户指定的转向比: 同一进口 edge 未指定的出口按 (1 - sum) 均分."""
    grouped: dict[str, dict[str, np.ndarray | None]] = {}
    for raw_key, values in turn_ratios.items():
        from_edge, to_edge = edge_pair(raw_key)
        if from_edge not in default_weights:
            raise ValueError(f"SIM: 转向比起点 edge '{from_edge}' 在路网中没有出口连接。")
        if to_edge not in default_weights[from_edge]:
            raise ValueError(
                f"SIM: 转向比连接 '{from_edge} -> {to_edge}' 不存在于路网中 "
                f"(可用出口: {sorted(default_weights[from_edge])})。"
            )
        arr = np.asarray(values, dtype=float)
        if len(arr) != n_intervals:
            raise ValueError(
                f"SIM: turn_ratios[{raw_key!r}] 长度 ({len(arr)}) 与 intervals 长度 ({n_intervals}) 不一致。"
            )
        if (arr < 0).any():
            raise ValueError(f"SIM: turn_ratios[{raw_key!r}] 不能包含负概率。")
        if from_edge not in grouped:
            grouped[from_edge] = {dst: None for dst in default_weights[from_edge]}
        grouped[from_edge][to_edge] = arr

    resolved: dict[str, dict[str, np.ndarray]] = {}
    for from_edge, dest_map in grouped.items():
        total = np.zeros(n_intervals, dtype=float)
        unset = [dst for dst, val in dest_map.items() if val is None]
        for val in dest_map.values():
            if val is not None:
                total += val
        if unset and ((1.0 - total) < -1e-6).any():
            raise ValueError(f"SIM: edge '{from_edge}' 的转向概率之和超过 1 (最大 {total.max():.6f})。")
        remainder = np.maximum(0.0, 1.0 - total) / len(unset) if unset else None
        resolved[from_edge] = {dst: (remainder if val is None else val) for dst, val in dest_map.items()}
    return resolved


def write_turndef(
    net_file: str | Path,
    intervals: Sequence[float],
    turn_ratios: Mapping[EdgePair, Sequence[float]],
    output_file: str | Path = "testflow.turndefs.xml",
) -> Path:
    """一步写出 SUMO 转向比 ``.turndefs.xml`` 文件, 返回生成路径."""
    iv = list(intervals)
    if any(m <= 0 for m in iv):
        raise ValueError(f"SIM: intervals 必须全部大于 0, 当前为 {iv}.")

    net = sumolib.net.readNet(str(net_file))
    defaults = _default_turn_weights(net)
    overrides = _resolve_overrides(defaults, turn_ratios, len(iv))

    lines: list[str] = ['<?xml version="1.0" encoding="UTF-8"?>', "<turns>"]
    begin_s = 0.0
    for step_idx, minutes in enumerate(iv):
        end_s = begin_s + minutes * 60.0
        lines.append(f'    <interval begin="{begin_s:g}" end="{end_s:g}">')
        for from_edge in sorted(defaults):
            edge_override = overrides.get(from_edge)
            for to_edge in sorted(defaults[from_edge]):
                prob = (
                    float(edge_override[to_edge][step_idx])
                    if edge_override is not None
                    else defaults[from_edge][to_edge]
                )
                lines.append(
                    f'        <edgeRelation from="{from_edge}" to="{to_edge}" probability="{prob:.10g}"/>'
                )
        lines.append("    </interval>")
        begin_s = end_s
    lines.append("</turns>")

    path = Path(output_file)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    logger.info(f"SIM: TurnDef 文件写入成功, {path}.")
    return path
