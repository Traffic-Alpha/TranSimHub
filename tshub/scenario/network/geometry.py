"""
@Author: WANG Maonan
@Date: 2023-09-22 14:16:02
@Description: 路网几何的小工具 (车道 / 路口 / 建筑的多边形)
+ SUMO 中的 shape 是 'x1,y1 x2,y2 ...' 形式的字符串, 这里统一转为 ((x1, y1), (x2, y2), ...);
+ 车道只保存中心线和宽度, 边界多边形由中心线按宽度外扩得到 (这个过程不可逆).
LastEditTime: 2026-11-05
"""

import math
from collections.abc import Iterable

import sumolib

Point = tuple[float, float]
Shape = tuple[Point, ...]


def parse_shape(shape) -> Shape:
    """'x1,y1 x2,y2 ...' -> ((x1, y1), (x2, y2), ...), 已经是点序列时直接转为 tuple"""
    if shape is None:
        return ()
    if isinstance(shape, str):
        pts = []
        for point in shape.split():
            coords = point.split(",")
            if len(coords) >= 2:
                pts.append((float(coords[0]), float(coords[1])))
        return tuple(pts)
    return tuple((float(point[0]), float(point[1])) for point in shape)


def close_ring(shape: Iterable[Point]) -> Shape:
    """首尾相连的多边形, 空 shape 原样返回"""
    shape = tuple((float(p[0]), float(p[1])) for p in shape)
    if shape and shape[0] != shape[-1]:
        shape = shape + (shape[0],)
    return shape


def lane_boundary(center: Iterable[Point], width: float) -> Shape:
    """车道中心线按宽度外扩得到的边界多边形"""
    if not math.isfinite(width) or width <= 0:
        raise ValueError(f"车道宽度 width 需要为正有限数, 现在是 {width}.")
    pts = []
    for p in center:
        pt = (float(p[0]), float(p[1]))
        if not pts or pt != pts[-1]:
            pts.append(pt)
    if len(pts) < 2:
        raise ValueError(f"车道中心线去重后至少需要 2 个点, 现在只有 {len(pts)} 个.")
    return tuple((float(p[0]), float(p[1])) for p in sumolib.geomhelper.line2boundary(pts, width))
