"""
@Author: WANG Maonan
@Date: 2026-11-06
@Description: 轨迹相关的工具函数 (车辆的 waypoint 控制与飞行器共用)
+ 角度: 数学角度 yaw (弧度, +x 轴为 0, 逆时针为正) 与 SUMO 角度 (度, 正北为 0, 顺时针) 的转换;
+ 坐标系: 自车坐标系 (ego, x 向前, y 向左) 与世界坐标系 (world) 的转换;
+ 折线: 累积弧长, 投影 (最近点), 按弧长取点;
+ 按时间插值: 给定 (t_i, p_i), 求任意时刻的位置 / 朝向 / 速度.
只使用 math, 不依赖 SUMO, 可以单独测试.
LastEditTime: 2026-11-06
"""

import bisect
import math
from collections.abc import Sequence

Point = tuple[float, float]


# ----------------------------------------------------------------------
# 角度
# ----------------------------------------------------------------------
def wrap_angle(angle: float) -> float:
    """把角度 (弧度) 限制在 (-pi, pi]"""
    angle = math.fmod(angle + math.pi, 2 * math.pi)
    if angle <= 0:
        angle += 2 * math.pi
    return angle - math.pi


def yaw_to_sumo_angle(yaw: float) -> float:
    """数学角度 (弧度, +x 为 0, 逆时针) -> SUMO 角度 (度, 正北 +y 为 0, 顺时针)

    两个角度的零点相差 90 度, 旋转方向相反, 所以 sumo = 90 - deg(yaw), 再取模到 [0, 360)
    例如 yaw = 0 (朝东) -> 90; yaw = pi/2 (朝北) -> 0; yaw = pi (朝西) -> 270.
    """
    angle = (90.0 - math.degrees(yaw)) % 360.0
    return 0.0 if angle >= 360.0 else angle


def sumo_angle_to_yaw(angle: float) -> float:
    """SUMO 角度 (度) -> 数学角度 (弧度, (-pi, pi]), 是 yaw_to_sumo_angle 的逆变换"""
    return wrap_angle(math.radians(90.0 - angle))


# ----------------------------------------------------------------------
# 坐标系
# ----------------------------------------------------------------------
def ego_to_world(point: Sequence[float], origin: Point, yaw: float) -> Point:
    """自车坐标系 (x 向前, y 向左) 的点转换到世界坐标系

    二维旋转 + 平移:
        X = x0 + x * cos(yaw) - y * sin(yaw)
        Y = y0 + x * sin(yaw) + y * cos(yaw)
    """
    x, y = point[0], point[1]
    c, s = math.cos(yaw), math.sin(yaw)
    return (origin[0] + x * c - y * s, origin[1] + x * s + y * c)


def world_to_ego(point: Sequence[float], origin: Point, yaw: float) -> Point:
    """世界坐标系的点转换到自车坐标系, 是 ego_to_world 的逆变换 (先平移, 再旋转 -yaw)"""
    dx, dy = point[0] - origin[0], point[1] - origin[1]
    c, s = math.cos(yaw), math.sin(yaw)
    return (dx * c + dy * s, -dx * s + dy * c)


# ----------------------------------------------------------------------
# 折线
# ----------------------------------------------------------------------
def cumulative_length(points: Sequence[Point]) -> list[float]:
    """折线每个点处的累积弧长, 第一个点为 0"""
    if len(points) == 0:
        return []
    s = [0.0]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        s.append(s[-1] + math.hypot(x1 - x0, y1 - y0))
    return s


def segment_directions(
    points: Sequence[Point], default: float = 0.0, min_length: float = 1e-6
) -> list[float]:
    """每一段 (points[i] -> points[i+1]) 的方向 (弧度), 共 len(points) - 1 个

    短于 min_length 的段 (例如车辆停止时的重复点) 认为没有方向, 沿用前一段的方向;
    开头的短段使用第一个有效方向, 全部都是短段时为 default.
    min_length 不能太小: 几厘米的位移 (例如停车时的数值误差) 算出的方向是任意的.
    """
    raw = []  # 零长度段为 None
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        raw.append(math.atan2(y1 - y0, x1 - x0) if math.hypot(x1 - x0, y1 - y0) > min_length else None)
    last = next((h for h in raw if h is not None), default)
    directions = []
    for h in raw:
        last = h if h is not None else last
        directions.append(last)
    return directions


def segment_headings(points: Sequence[Point], default: float = 0.0, min_length: float = 1e-6) -> list[float]:
    """每个点的切线方向 (弧度), 共 len(points) 个

    中间点取前后两段方向的平均 (单位向量相加再求角度, 避免在 -pi / pi 附近直接平均出错),
    两端的点使用第一段 / 最后一段的方向; 短段的处理见 segment_directions.
    """
    if len(points) < 2:
        return [default] * len(points)
    seg = segment_directions(points, default, min_length)
    headings = [seg[0]]
    for before, after in zip(seg, seg[1:]):
        sx = math.sin(before) + math.sin(after)
        cx = math.cos(before) + math.cos(after)
        headings.append(before if math.hypot(sx, cx) < 1e-9 else math.atan2(sx, cx))
    headings.append(seg[-1])
    return headings


def point_at_distance(points: Sequence[Point], cum_s: Sequence[float], s: float) -> tuple[Point, float]:
    """折线上弧长为 s 的点与该处的方向; s 超出两端时沿第一段 / 最后一段延长线外推"""
    if len(points) == 0:
        raise ValueError("points 不能为空.")
    if len(points) == 1:
        return tuple(points[0]), 0.0
    if s <= 0:
        i = 0
        while i < len(points) - 2 and (cum_s[i + 1] - cum_s[i]) <= 1e-9:
            i += 1
    elif s >= cum_s[-1]:
        i = len(points) - 2
        while i > 0 and (cum_s[i + 1] - cum_s[i]) <= 1e-9:
            i -= 1
    else:
        i = max(0, min(bisect.bisect_right(cum_s, s) - 1, len(points) - 2))
    (x0, y0), (x1, y1) = points[i], points[i + 1]
    length = cum_s[i + 1] - cum_s[i]
    heading = math.atan2(y1 - y0, x1 - x0) if length > 1e-9 else 0.0
    ratio = (s - cum_s[i]) / length if length > 1e-9 else 0.0
    # 线性插值 p = p_i + ratio * (p_{i+1} - p_i); ratio 可以 < 0 或 > 1, 此时就是外推
    return (x0 + ratio * (x1 - x0), y0 + ratio * (y1 - y0)), heading


def project_to_polyline(
    points: Sequence[Point],
    cum_s: Sequence[float],
    p: Sequence[float],
    start_index: int = 0,
    end_index: int | None = None,
) -> tuple[float, float, int]:
    """点 p 在折线上的投影 (最近点)

    对每一段 [a, b] 求投影参数 u = ((p - a)·(b - a)) / |b - a|^2, 截断到 [0, 1] 得到段上的最近点,
    取所有段中距离最小的一个.

    Args:
        start_index: 从第几段开始搜索. 车辆沿路径前进, 从上一次的位置开始搜可以避免
            路径自交 (例如掉头) 时投影跳回前面的段.
        end_index: 可选的搜索结束段索引 (不含), None 表示搜索到折线末端.

    Returns:
        (s, distance, segment_index): 投影点的弧长, 点到折线的距离, 所在的段
    """
    if len(points) == 0:
        raise ValueError("points 不能为空.")
    if len(points) == 1:
        return 0.0, math.hypot(p[0] - points[0][0], p[1] - points[0][1]), 0
    n_seg = len(points) - 1
    start = min(max(0, start_index), n_seg - 1)
    end = n_seg if end_index is None else min(n_seg, max(start + 1, end_index))
    best = (float("inf"), 0.0, start)
    for i in range(start, end):
        (ax, ay), (bx, by) = points[i], points[i + 1]
        dx, dy = bx - ax, by - ay
        length2 = dx * dx + dy * dy
        u = 0.0 if length2 < 1e-12 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / length2))
        qx, qy = ax + u * dx, ay + u * dy
        d = math.hypot(p[0] - qx, p[1] - qy)
        if d < best[0]:
            best = (d, cum_s[i] + u * math.sqrt(length2), i)
    distance, s, index = best
    return s, distance, index


# ----------------------------------------------------------------------
# 按时间插值
# ----------------------------------------------------------------------
def interpolate_in_time(
    times: Sequence[float], points: Sequence[Point], t: float, headings: Sequence[float] | None = None
) -> tuple[Point, float, float]:
    """在时间参数化的折线 (t_i, p_i) 上插值, 返回 (位置, 朝向, 速度)

    位置: 线性插值 p(t) = p_i + (t - t_i) / (t_{i+1} - t_i) * (p_{i+1} - p_i);
    速度: 这一段的平均速度 |p_{i+1} - p_i| / (t_{i+1} - t_i) (分段常速);
    朝向: 给出 headings 时对角度插值 (走最短的旋转方向), 否则使用这一段的方向.
    t 超出 [t_0, t_n] 时截断到两端 (速度为 0); 恰好在 t_0 / t_n 时速度为第一段 / 最后一段的速度
    (否则轨迹刚开始的那一刻参考速度为 0, 跟踪器会误以为要刹车).
    """
    if len(times) == 0 or len(points) == 0:
        raise ValueError("times 和 points 不能为空.")
    if len(times) != len(points):
        raise ValueError(f"times ({len(times)}) 与 points ({len(points)}) 长度不一致.")
    if headings is not None and len(headings) != len(points):
        raise ValueError(f"headings ({len(headings)}) 与 points ({len(points)}) 长度不一致.")
    if t < times[0] - 1e-9 or len(times) == 1:
        h = headings[0] if headings is not None else 0.0
        return tuple(points[0]), h, 0.0
    if t > times[-1] + 1e-9:  # 超过终点: 停在终点
        i = len(times) - 2
        if headings is not None:
            h = headings[-1]
        else:
            while (
                i > 0 and math.hypot(points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1]) <= 1e-9
            ):
                i -= 1
            dx, dy = points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1]
            h = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-9 else 0.0
        return tuple(points[-1]), h, 0.0
    # 恰好在终点时仍然属于最后一段 (ratio = 1), 速度是最后一段的速度, 而不是 0
    i = max(0, min(bisect.bisect_right(times, t) - 1, len(times) - 2))
    (x0, y0), (x1, y1) = points[i], points[i + 1]
    dt = times[i + 1] - times[i]
    if dt <= 0:
        raise ValueError(f"times 必须严格递增, 第 {i} 段 dt={dt}.")
    ratio = max(0.0, min(1.0, (t - times[i]) / dt))
    length = math.hypot(x1 - x0, y1 - y0)
    if headings is not None:
        h = headings[i] + ratio * wrap_angle(headings[i + 1] - headings[i])
    else:
        h = math.atan2(y1 - y0, x1 - x0)
    return (x0 + ratio * (x1 - x0), y0 + ratio * (y1 - y0)), wrap_angle(h), length / dt
