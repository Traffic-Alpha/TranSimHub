"""
@Author: WANG Maonan
@Date: 2023-08-24 17:07:29
@Description: 路网静态连接信息查询 (信号灯 ID、边进出口连接、信号灯受控车道连接).
LastEditTime: 2026-12-11
"""

import logging
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import sumolib

from tshub.scenario.network.movements import is_signal_lane

logger = logging.getLogger(__name__)

NetSource = str | Path | sumolib.net.Net


def _load_net(net: NetSource, with_internal: bool = False) -> sumolib.net.Net:
    if isinstance(net, sumolib.net.Net):
        return net
    return sumolib.net.readNet(str(net), withInternal=with_internal)


def get_tls_ids(net_file: NetSource) -> list[str]:
    """返回路网中全部信号灯 (tlLogic) 的 ID 列表."""
    net = _load_net(net_file)
    return [tls.getID() for tls in net.getTrafficLights()]


def get_edge_connections(
    net: NetSource,
    edge_id: str,
) -> dict[str, dict[str, list[dict[str, str]]]]:
    """获取指定 edge 的入口 (In) 与出口 (Out) 车道连接信息."""
    loaded = _load_net(net)
    edge = loaded.getEdge(edge_id)
    inout_info: dict[str, dict[str, list[dict[str, str]]]] = {"In": {}, "Out": {}}

    for incoming_edge, conns in edge.getIncoming().items():
        incoming_id = incoming_edge.getID()
        logger.debug(f"SIM: {incoming_id}-->{edge_id}")
        inout_info["In"][incoming_id] = [
            {
                "fromLane": c.getFromLane().getID(),
                "toLane": c.getToLane().getID(),
                "direction": c.getDirection(),
            }
            for c in conns
        ]

    for outgoing_edge, conns in edge.getOutgoing().items():
        outgoing_id = outgoing_edge.getID()
        logger.debug(f"SIM: {edge_id}-->{outgoing_id}")
        inout_info["Out"][outgoing_id] = [
            {
                "fromLane": c.getFromLane().getID(),
                "toLane": c.getToLane().getID(),
                "direction": c.getDirection(),
            }
            for c in conns
        ]

    return inout_info


def _tls_connections_from_net(
    net: sumolib.net.Net,
    tls_ids: Sequence[str] | None,
    keep_connection: bool,
) -> dict[str, list[list[Any]]]:
    target_ids = list(tls_ids) if tls_ids is not None else [t.getID() for t in net.getTrafficLights()]
    target_set = set(target_ids)
    by_tls: dict[str, dict[int, list[list[Any]]]] = {tid: {} for tid in target_ids}

    for edge in net.getEdges():
        if edge.isSpecial():
            continue
        for lane in edge.getLanes():
            if not is_signal_lane(lane.getPermissions()):
                continue
            from_edge = edge.getID()
            from_lane = lane.getID()
            lane_len = lane.getLength()
            for conn in lane.getOutgoing():
                tid = conn.getTLSID()
                link_idx = conn.getTLLinkIndex()
                if tid not in target_set or link_idx < 0:
                    continue
                row = [
                    from_edge,
                    conn.getTo().getID(),
                    from_lane,
                    conn.getToLane().getID(),
                    conn.getViaLaneID() or "",
                    conn.getDirection(),
                    lane_len,
                ]
                by_tls[tid].setdefault(link_idx, []).append(row)

    result: dict[str, list[list[Any]]] = {}
    tls_map = {t.getID(): t for t in net.getTrafficLights()}
    for tid in target_ids:
        indexed = by_tls[tid]
        if not keep_connection:
            rows: list[list[Any]] = []
            for idx in sorted(indexed):
                rows.extend(indexed[idx])
            result[tid] = rows
        else:
            tls_obj = tls_map.get(tid)
            programs = list(tls_obj.getPrograms().values()) if tls_obj is not None else []
            n_links = (
                len(programs[0].getPhases()[0].state)
                if (programs and programs[0].getPhases())
                else (max(indexed, default=-1) + 1)
            )
            result[tid] = [
                indexed[idx][0] if idx in indexed else [None, None, None, None, None, None, None]
                for idx in range(n_links)
            ]
    return result


def get_tls_connections(
    source: NetSource,
    tls_ids: Sequence[str] | None = None,
    keep_connection: bool = False,
) -> dict[str, list[list[Any]]]:
    """获取信号灯受控车道连接, 支持直接传 ``.net.xml`` / ``sumolib.net.Net``.

    Returns:
        ``{tls_id: [[fromEdge, toEdge, fromLane, toLane, internalLane, direction, fromLane_length], ...]}``.
        ``keep_connection=True`` 时用全 ``None`` 行占位空连接与人行道, 保持与 ``phase.state`` 下标一一对应.
    """
    net = _load_net(source, with_internal=True)
    return _tls_connections_from_net(net, tls_ids, keep_connection)
