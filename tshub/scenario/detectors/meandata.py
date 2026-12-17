"""
@Author: WANG Maonan
@Date: 2026-07-31 10:00:00
@Description: 写出 meandata (edgeData / laneData) 的 SUMO additional 文件, 用于导出宏观交通状态.
输出通过 SumoConfig(outputs=SumoOutputs(additional_files=[...])) 传入 SUMO (-a),
并用 tshub.data.analysis.MeanData 读取.
LastEditTime: 2026-12-11
"""

import logging
from collections.abc import Sequence
from pathlib import Path

import sumolib

logger = logging.getLogger(__name__)


def write_meandata(
    output_file: str | Path,
    edge_data_file: str | None = None,
    lane_data_file: str | None = None,
    period: int = 60,
    meandata_id: str = "macro",
    exclude_empty: str = "defaults",
    with_internal: bool = False,
    begin: int | None = None,
    end: int | None = None,
    extra_attributes: Sequence[str] | None = None,
) -> Path:
    """写出 meandata (edgeData / laneData) 的 ``.add.xml`` 文件, 返回生成路径."""
    if edge_data_file is None and lane_data_file is None:
        raise ValueError("edge_data_file 与 lane_data_file 至少要指定一个。")
    if exclude_empty not in ("false", "true", "defaults"):
        raise ValueError(f"exclude_empty 只能是 'false'/'true'/'defaults', 当前是 {exclude_empty}.")
    if period <= 0:
        raise ValueError(f"period 必须大于 0, 当前是 {period}.")
    if begin is not None and end is not None and begin >= end:
        raise ValueError(f"begin ({begin}) 必须小于 end ({end}).")

    doc = sumolib.xml.create_document("additional")

    def _add(tag: str, data_file: str, element_id: str) -> None:
        el = doc.addChild(tag)
        el.setAttribute("id", element_id)
        el.setAttribute("file", data_file)
        el.setAttribute("period", str(period))
        el.setAttribute("excludeEmpty", exclude_empty)
        el.setAttribute("withInternal", "true" if with_internal else "false")
        if begin is not None:
            el.setAttribute("begin", str(begin))
        if end is not None:
            el.setAttribute("end", str(end))
        if extra_attributes:
            el.setAttribute("writeAttributes", " ".join(extra_attributes))

    if edge_data_file is not None:
        _add("edgeData", edge_data_file, f"{meandata_id}_edge")
    if lane_data_file is not None:
        _add("laneData", lane_data_file, f"{meandata_id}_lane")

    path = Path(output_file)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(doc.toXML(), encoding="utf-8")
    logger.info(
        f"SIM: 完成 MeanData Additions 文件写入, {path} "
        f"(period={period}s, edge={edge_data_file}, lane={lane_data_file})."
    )
    return path
