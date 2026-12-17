"""
@Author: WANG Maonan
@Date: 2026-11-25
@Description: 信号灯路口的 movement, 静态路网 (topology.TLSInfo, sumolib) 与信号灯模块 (obs['tls'], traci) 共用这一份定义,
两边的 movement_ids 完全相同.
+ link: 信号灯 state 字符串的第 i 个字母控制的车道连接 (fromLane -> toLane), 与 getControlledLinks 的顺序相同;
+ 只保留车辆的连接: 进口车道只允许行人通行 (人行道) 的 link 不算, 与探测器 (tshub.scenario.detectors) 的规则相同;
+ movement = 进口路段 + 转向, id 为 f'{fromEdge}--{direction}', 例如 'E0--s' 表示从 E0 驶入后直行,
  一个 movement 可以包含多条进口车道; movement_ids 按字母排序, 每次的顺序都相同;
+ 转向的定义与 SUMO 一致: s 直行, l 左转, r 右转, t 掉头, L 微左, R 微右.
"""

from collections import defaultdict
from collections.abc import Iterable, Sequence
from dataclasses import dataclass


@dataclass(frozen=True)
class Link:
    """信号灯控制的一个车道连接"""

    from_edge: str
    to_edge: str
    from_lane: str
    to_lane: str
    via: str  # 路口内部的车道
    direction: str  # s, l, r, t, L, R

    @property
    def movement_id(self) -> str:
        return f"{self.from_edge}--{self.direction}"


def is_signal_lane(allowed: Iterable[str]) -> bool:
    """进口车道是否计入信号灯的 movement: 不限制车型 (allowed 为空), 或者包含除行人外的任意车型"""
    allowed = set(allowed)
    return not allowed or bool(allowed - {"pedestrian"})


@dataclass
class Movements:
    """一个信号灯的 movement 结构 (由 movement_structure 得到)"""

    movement_ids: list[str]  # 按字母排序
    movement_directions: dict[str, str]  # movement -> 方向
    movement_lane_ids: dict[str, list[str]]  # movement 包含的进口车道
    fromEdge_toEdge: dict[str, list[str]]  # movement -> [fromEdge, toEdge, fromLane, toLane] (最后一个 link)
    in_roads: list[str]  # 进口路段 (排序)
    out_roads: list[str]  # 出口路段 (排序)
    roads_lanes: dict[str, list[str]]  # 每个路段用到的车道

    def phase_movements(self, links: Sequence[Link | None], state: str, colors: str = "G") -> list[str]:
        """信号灯 state 中灯色在 colors 里的 link 对应的 movement (排序, 去重)"""
        return sorted(
            {
                link.movement_id
                for link, color in zip(links, state, strict=True)
                if link is not None and color in colors
            }
        )


def movement_structure(links: Sequence[Link | None]) -> Movements:
    """由信号灯的 link (第 i 个对应 state 的第 i 个字母, 不计入的 link 为 None) 得到 movement 结构"""
    valid = [link for link in links if link is not None]
    movement_lanes = defaultdict(set)
    road_lanes = defaultdict(set)
    directions, from_to = {}, {}
    for link in valid:
        movement_lanes[link.movement_id].add(link.from_lane)
        directions[link.movement_id] = link.direction
        from_to[link.movement_id] = [link.from_edge, link.to_edge, link.from_lane, link.to_lane]
        road_lanes[link.from_edge].add(link.from_lane)
        road_lanes[link.to_edge].add(link.to_lane)
    return Movements(
        movement_ids=sorted(movement_lanes),
        movement_directions=directions,
        movement_lane_ids={m: sorted(lanes) for m, lanes in movement_lanes.items()},
        fromEdge_toEdge=from_to,
        in_roads=sorted({link.from_edge for link in valid}),
        out_roads=sorted({link.to_edge for link in valid}),
        roads_lanes={edge: sorted(lanes) for edge, lanes in road_lanes.items()},
    )
