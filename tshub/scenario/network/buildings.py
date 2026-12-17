"""
@Author: WANG Maonan
@Date: 2023-09-22 14:16:02
@Description: 路网周围的建筑 (poly 文件), 用于无人机的遮挡 / 可视范围等
+ 建筑的多边形来自 polyconvert 生成的 *.poly.xml;
+ 提供 osm 文件时, 从 osm 的 building:levels 中补充层数
  (https://wiki.openstreetmap.org/wiki/Key:building:levels), 没有时默认 1 层.
LastEditTime: 2026-11-25
"""

import math
from dataclasses import dataclass

import sumolib

from tshub.scenario.network.geometry import Shape, parse_shape
from tshub.scenario.network.topology import Features


@dataclass
class BuildingInfo(Features):
    id: str
    building_type: str  # poly 文件中的 type, 例如 building, building.yes
    shape: Shape  # 建筑底面的多边形
    levels: int = 1  # 建筑层数


def load_buildings(poly_file: str, osm_file: str | None = None) -> dict[str, BuildingInfo]:
    """读取 poly 文件中的所有多边形, 有 osm 文件时补充建筑层数"""
    buildings: dict[str, BuildingInfo] = {}
    for poly in sumolib.xml.parse(poly_file, "poly"):
        shape = parse_shape(poly.shape)
        if not shape:
            continue
        buildings[poly.id] = BuildingInfo(
            id=poly.id,
            building_type=poly.type or "",
            shape=shape,
        )
    if osm_file is not None and buildings:
        by_osm_id: dict[str, list[str]] = {}
        for poly_id in buildings:
            by_osm_id.setdefault(poly_id.split("#", 1)[0], []).append(poly_id)
        for element_name in ("way", "relation"):
            for elem in sumolib.xml.parse(osm_file, element_name):
                poly_ids = by_osm_id.get(elem.id)
                if not poly_ids or elem.tag is None:
                    continue
                tags = {tag.k: tag.v for tag in elem.tag}
                levels = _to_int(tags.get("building:levels"))
                if levels is not None:
                    for poly_id in poly_ids:
                        buildings[poly_id].levels = levels
    return buildings


def _to_int(value) -> int | None:
    """osm 中的层数可能是 '3', '3.5' 或者非法字符串; 仅接受 >= 1 的有限数"""
    try:
        val = float(value)
        if not math.isfinite(val):
            return None
        levels = int(val)
        return levels if levels >= 1 else None
    except (TypeError, ValueError, OverflowError):
        return None
