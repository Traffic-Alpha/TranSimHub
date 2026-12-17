"""
@Author: WANG Maonan
@Date: 2023-09-25 15:01:48
@Description: OSM -> SUMO 场景. 使用时只需一个接口:

    from tshub.scenario.osm import osm_to_sumo
    files = osm_to_sumo("berlin.osm", "./berlin/")   # 依次生成 berlin.net.xml, berlin.poly.xml

各文件:
    build.py     osm_to_sumo (入口); build_network / build_polygons 是其中的单个步骤
    typemaps.py  选择、叠加 OSM 标签 -> SUMO 类型的对照表 (osm_types/)
    poly_tags.py 地物转换前后对建筑标签的补充 (build_polygons 自动调用)
@LastEditTime: 2026-11-08
"""

from tshub.scenario.osm.build import (
    NETCONVERT_OPTIONS,
    SumoNetworkFiles,
    build_network,
    build_polygons,
    osm_to_sumo,
)
from tshub.scenario.osm.typemaps import builtin_typemaps, merge_typemaps, resolve_typemaps

__all__ = [
    "osm_to_sumo",
    "build_network",
    "build_polygons",
    "SumoNetworkFiles",
    "NETCONVERT_OPTIONS",
    "builtin_typemaps",
    "resolve_typemaps",
    "merge_typemaps",
]
