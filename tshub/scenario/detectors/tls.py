"""
@Author: WANG Maonan
@Date: 2023-09-01 15:24:03
@Description: 写出信号灯输出 (SaveTLSStates / SaveTLSProgram / SaveTLSSwitchStates / SaveTLSSwitchTimes)
的 SUMO additional 文件 (.add.xml).
LastEditTime: 2026-12-11
"""

import logging
import re
from collections.abc import Sequence
from pathlib import Path

import sumolib

from tshub.scenario.network import get_tls_ids

logger = logging.getLogger(__name__)

TLS_EVENT_TYPES = (
    "SaveTLSStates",
    "SaveTLSProgram",
    "SaveTLSSwitchStates",
    "SaveTLSSwitchTimes",
)


def _sanitize_filename_part(value: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9._-]+", "_", str(value)).strip(".")
    return cleaned or "tls"


def write_tls_outputs(
    net_file: str | Path,
    output_file: str | Path,
    tls_ids: Sequence[str] | None = None,
    event_types: Sequence[str] = TLS_EVENT_TYPES,
) -> Path:
    """为路网中的信号灯写出 ``<timedEvent>`` 输出配置的 ``.add.xml`` 文件, 返回生成路径."""
    targets = list(tls_ids) if tls_ids is not None else get_tls_ids(net_file)
    doc = sumolib.xml.create_document("additional")
    for event_type in event_types:
        for tls_id in targets:
            safe_id = _sanitize_filename_part(tls_id)
            ev = doc.addChild("timedEvent")
            ev.setAttribute("type", event_type)
            ev.setAttribute("source", tls_id)
            ev.setAttribute("dest", f"{event_type}_{safe_id}.out.xml")

    path = Path(output_file)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(doc.toXML(), encoding="utf-8")
    logger.info(f"SIM: 完成 TLS Additions 文件写入, {path}.")
    return path
