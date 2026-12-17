"""
@Author: WANG Maonan
@Date: 2023-08-24 16:35:24
@Description: 写出 SUMO 探测器 additional 文件 (E1 / E1_internal / E2 / E3).
+ 支持直接传 .net.xml (静态解析, 无需启动 TraCI) 或已连接的 TraCI sumo 对象;
+ 自动跳过人行道 (规则与 tshub.scenario.network.movements.is_signal_lane 一致).
LastEditTime: 2026-12-11
"""

import logging
from collections import defaultdict
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import sumolib

from tshub.scenario.network import get_tls_connections
from tshub.sim.traffic_light.queries import live_tls_connections

logger = logging.getLogger(__name__)

DEFAULT_DETECTORS: dict[str, dict[str, Any]] = {
    "e1": {},
    "e1_internal": {},
    "e2": {"detector_length": 100},
    "e3": {},
}


def _adjust_length(requested_length: float, distance_to_tls: float, lane_length: float) -> float:
    """根据车道长度与距停止线距离截断 E2 探测器长度, 保证返回值 > 0."""
    if requested_length <= 0:
        raise ValueError(f"SIM: detector_length 必须大于 0, 当前为 {requested_length}.")
    min_len = min(0.1, lane_length) if lane_length > 0 else 0.1
    effective_dist = min(max(0.0, distance_to_tls), max(0.0, lane_length - min_len))
    available = max(min_len, lane_length - effective_dist)
    return min(available, requested_length)


def _adjust_position(detector_length: float, distance_to_tls: float, lane_length: float) -> float:
    """计算探测器起点在车道上的 pos (车道入口为 0, 停止线在 lane_length)."""
    return max(0.0, lane_length - detector_length - distance_to_tls)


def _lane_directions(tls_connections: Mapping[str, list[list[Any]]]) -> dict[str, str]:
    """每个进口车道对应的转向字符串 (多功能车道如 'rs', 去重)."""
    lane2dir: dict[str, str] = defaultdict(str)
    for conns in tls_connections.values():
        for info in conns:
            from_lane, direction = info[2], info[5]
            if direction not in lane2dir[from_lane]:
                lane2dir[from_lane] += direction
    return lane2dir


def _write_xml(doc, output_file: str | Path) -> Path:
    path = Path(output_file)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(doc.toXML(), encoding="utf-8")
    return path


def _write_e1(
    tls_connections: Mapping[str, list[list[Any]]],
    output_file: str | Path,
    results_file: str = "e1.output.xml",
    distance_to_TLS: float = 2.0,
    freq: int = 60,
) -> Path:
    lane2dir = _lane_directions(tls_connections)
    seen = set()
    doc = sumolib.xml.create_document("additional")
    for tls_id, conns in tls_connections.items():
        for info in conns:
            from_edge, from_lane, lane_len = info[0], info[2], info[6]
            if from_lane in seen:
                continue
            seen.add(from_lane)
            pos = _adjust_position(0.0, distance_to_TLS, lane_len)
            det = doc.addChild("e1Detector")
            det.setAttribute("id", f"e1det--{tls_id}--{from_edge}--{from_lane}--{lane2dir[from_lane]}")
            det.setAttribute("lane", str(from_lane))
            det.setAttribute("pos", str(pos))
            det.setAttribute("freq", str(freq))
            det.setAttribute("file", results_file)
            det.setAttribute("friendlyPos", "true")
    path = _write_xml(doc, output_file)
    logger.info(f"SIM: E1 探测器文件写入完成, {path}.")
    return path


def _write_e1_internal(
    tls_connections: Mapping[str, list[list[Any]]],
    output_file: str | Path,
    results_file: str = "e1_internal.output.xml",
    freq: int = 60,
) -> Path:
    doc = sumolib.xml.create_document("additional")
    for tls_id, conns in tls_connections.items():
        for info in conns:
            from_edge, from_lane, to_lane, internal_lane, direction = (
                info[0],
                info[2],
                info[3],
                info[4],
                info[5],
            )
            if not internal_lane:
                continue
            det = doc.addChild("e1Detector")
            det.setAttribute(
                "id", f"e1det_internal--{tls_id}--{from_edge}--{from_lane}--{to_lane}--{direction}"
            )
            det.setAttribute("lane", str(internal_lane))
            det.setAttribute("pos", "3")
            det.setAttribute("freq", str(freq))
            det.setAttribute("file", results_file)
            det.setAttribute("friendlyPos", "true")
    path = _write_xml(doc, output_file)
    logger.info(f"SIM: E1 Internal 探测器文件写入完成, {path}.")
    return path


def _write_e2(
    tls_connections: Mapping[str, list[list[Any]]],
    output_file: str | Path,
    results_file: str = "e2.output.xml",
    detector_length: float = 100.0,
    distance_to_TLS: float = 0.1,
    freq: int = 60,
) -> Path:
    lane2dir = _lane_directions(tls_connections)
    seen = set()
    doc = sumolib.xml.create_document("additional")
    for tls_id, conns in tls_connections.items():
        for info in conns:
            from_edge, from_lane, lane_len = info[0], info[2], info[6]
            if from_lane in seen:
                continue
            seen.add(from_lane)
            length = _adjust_length(detector_length, distance_to_TLS, lane_len)
            pos = _adjust_position(length, distance_to_TLS, lane_len)
            det = doc.addChild("laneAreaDetector")
            det.setAttribute("id", f"e2det--{tls_id}--{from_edge}--{from_lane}--{lane2dir[from_lane]}")
            det.setAttribute("lane", str(from_lane))
            det.setAttribute("pos", str(pos))
            det.setAttribute("length", str(length))
            det.setAttribute("freq", str(freq))
            det.setAttribute("file", results_file)
            det.setAttribute("friendlyPos", "true")
    path = _write_xml(doc, output_file)
    logger.info(f"SIM: E2 探测器文件写入完成, {path}.")
    return path


def _write_e3(
    tls_connections: Mapping[str, list[list[Any]]],
    output_file: str | Path,
    results_file: str = "e3.output.xml",
    distance_to_TLS: float = 0.1,
    freq: int = 60,
) -> Path:
    dist = max(0.0, distance_to_TLS)
    lane_lengths = {info[2]: info[6] for conns in tls_connections.values() for info in conns if len(info) > 6}
    doc = sumolib.xml.create_document("additional")
    for tls_id, conns in tls_connections.items():
        grouped: dict[str, list[tuple]] = defaultdict(list)
        for info in conns:
            key = f"{info[0]}--{info[1]}--{info[5]}"
            grouped[key].append((info[2], info[3]))
        for key, lane_pairs in grouped.items():
            det = doc.addChild("e3Detector")
            det.setAttribute("id", f"e3det--{tls_id}--{key}")
            det.setAttribute("freq", str(freq))
            det.setAttribute("file", results_file)
            det.setAttribute("openEntry", "true")
            for from_lane in dict.fromkeys(fl for fl, _ in lane_pairs):
                lane_len = lane_lengths.get(from_lane)
                entry_pos = _adjust_position(0.0, dist, lane_len) if lane_len is not None else -dist
                entry = det.addChild("detEntry")
                entry.setAttribute("lane", from_lane)
                entry.setAttribute("pos", str(entry_pos))
                entry.setAttribute("friendlyPos", "true")
            for to_lane in dict.fromkeys(tl for _, tl in lane_pairs):
                exit_el = det.addChild("detExit")
                exit_el.setAttribute("lane", to_lane)
                exit_el.setAttribute("pos", str(dist))
                exit_el.setAttribute("friendlyPos", "true")
    path = _write_xml(doc, output_file)
    logger.info(f"SIM: E3 探测器文件写入完成, {path}.")
    return path


_WRITERS = {
    "e1": _write_e1,
    "e1_internal": _write_e1_internal,
    "e2": _write_e2,
    "e3": _write_e3,
}


def write_empty_additional(output_file: str | Path) -> Path:
    """写出一个空的 ``<additional/>`` 占位文件 (与 sumocfg 中声明的 additional 文件名对应)."""
    path = Path(output_file)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("<additional>\n</additional>\n", encoding="utf-8")
    return path


def write_detectors(
    source: Any,
    output_dir: str | Path,
    tls_ids: Sequence[str] | None = None,
    detectors: Mapping[str, Mapping[str, Any]] | None = None,
) -> dict[str, Path]:
    """为指定信号灯路口写出多种探测器 ``.add.xml`` 文件.

    Args:
        source: ``.net.xml`` 路径 / ``sumolib.net.Net`` (静态解析, 无需启动 TraCI) 或已连接的 TraCI ``sumo`` 对象.
        output_dir: 输出目录, 每个类型写为 ``{output_dir}/{name}.add.xml``.
        tls_ids: 目标信号灯 ID 列表; ``None`` 时为路网中全部信号灯生成.
        detectors: ``{类型: 参数字典}``, 支持 ``'e1' / 'e1_internal' / 'e2' / 'e3'``;
            ``None`` 时默认生成全部四种.

    Returns:
        ``{探测器类型: 生成的 .add.xml Path}``.
    """
    spec = DEFAULT_DETECTORS if detectors is None else detectors
    unknown = [name for name in spec if name not in _WRITERS]
    if unknown:
        raise ValueError(f"不支持的探测器类型 {unknown}, 可选值为 {list(_WRITERS)}.")

    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    if hasattr(source, "trafficlight"):
        tls_connections = live_tls_connections(source, tls_ids=tls_ids)
    else:
        tls_connections = get_tls_connections(source, tls_ids=tls_ids)

    written: dict[str, Path] = {}
    for name, params in spec.items():
        if "output_file" in params or "tls_connections" in params:
            raise ValueError(f"detectors[{name!r}] 不应包含保留参数 'output_file' 或 'tls_connections'.")
        output_file = out_root / f"{name}.add.xml"
        written[name] = _WRITERS[name](tls_connections, output_file, **params)
    return written
