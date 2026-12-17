"""
@Author: WANG Maonan
@Date: 2026-11-05
@Description: 路网的拓扑结构 (静态, 只读一次), 多路口信号灯控制时需要的连接关系
+ NodeInfo: 路口, 进入 / 离开的 edge, 相邻的路口, 所属的信号灯;
+ EdgeInfo: 路段, 起点 / 终点路口, 车道, 上游 / 下游路段, 以及去往每个下游路段的转向;
+ LaneInfo: 车道, 中心线与宽度, 可以通行的车辆类型, 上游 / 下游车道;
+ ConnectionInfo: 车道到车道的连接 (SUMO 中的 connection), 带转向与信号灯的 link index;
+ TLSInfo: 信号灯, 控制的路口与车道连接, movement (定义见 movements.py, 与 obs['tls'] 相同), 以及相邻的信号灯.
  相邻信号灯沿着路段向下游搜索 (按距离的最短路), 中间没有信号灯的路口 (例如 priority) 会被跳过,
  因此 A -> 无灯路口 -> B 时 A 与 B 也是相邻的, 距离为最短路径上路段长度之和.
转向的定义与 SUMO 一致: s 直行, l 左转, r 右转, t 掉头, L 微左, R 微右.
- https://sumo.dlr.de/docs/Networks/SUMO_Road_Networks.html
LastEditTime: 2026-11-25
"""

import heapq
from dataclasses import asdict, dataclass, field
from typing import Any

from tshub.scenario.network.geometry import Point, Shape, close_ring
from tshub.scenario.network.movements import Link, is_signal_lane, movement_structure

# SUMO 的掉头方向: 右行路网为 't', 左行路网 (lefthand="true") 为 'T' (LinkDirection TURN_LEFTHAND)
UTURNS = ("t", "T")


class Features:
    def get_features(self) -> dict[str, Any]:
        """转换为 dict (递归, 例如 TLSInfo.connections 也会转换)"""
        return asdict(self)


@dataclass
class ConnectionInfo(Features):
    from_edge: str
    to_edge: str
    from_lane: str
    to_lane: str
    direction: str  # s, l, r, t, L, R
    via: str = ""  # 路口内部的车道 (internal lane)
    tls_id: str = ""  # 控制这个连接的信号灯, 没有信号灯时为空
    link_index: int = -1  # 在信号灯 state 字符串中的位置, 没有信号灯时为 -1


@dataclass
class LaneInfo(Features):
    id: str
    edge_id: str
    index: int  # 车道编号, 0 是最右侧的车道
    length: float  # m
    width: float  # m
    max_speed: float  # m/s
    shape: Shape  # 中心线, 边界多边形见 RoadNetwork.lane_polygon
    allowed: tuple[str, ...] = ()  # 可以通行的车辆类型, 例如 passenger, bus, pedestrian
    next_lanes: list[str] = field(default_factory=list)  # 下游车道 (经过路口后)
    prev_lanes: list[str] = field(default_factory=list)  # 上游车道


@dataclass
class EdgeInfo(Features):
    id: str
    from_node: str
    to_node: str
    lane_ids: list[str]  # 按车道编号排序, 0 是最右侧的车道
    length: float  # m
    max_speed: float  # m/s
    name: str = ""  # 街道名 (OSM 路网才有)
    edge_type: str = ""  # 例如 highway.primary
    priority: int = -1
    downstream_edges: list[str] = field(default_factory=list)  # 经过 to_node 可以到达的路段
    upstream_edges: list[str] = field(default_factory=list)  # 经过 from_node 可以到达这里的路段
    turns: dict[str, str] = field(default_factory=dict)  # {下游路段: 转向}

    @property
    def num_lanes(self) -> int:
        return len(self.lane_ids)


@dataclass
class NodeInfo(Features):
    id: str
    node_type: str  # 例如 traffic_light, priority, dead_end
    coord: Point  # 路口中心
    shape: Shape  # 路口多边形 (首尾相连), 没有时为空
    incoming_edges: list[str] = field(default_factory=list)  # 驶入路口的路段
    outgoing_edges: list[str] = field(default_factory=list)  # 驶出路口的路段
    neighbors: list[str] = field(default_factory=list)  # 通过一条路段直接相连的路口
    tls_id: str = ""  # 控制这个路口的信号灯 (多个路口可以共用一个信号灯)


@dataclass
class TLSNeighbor(Features):
    tls_id: str  # 相邻的信号灯
    edges: tuple[str, ...]  # 从当前信号灯到相邻信号灯经过的路段
    distance: float  # 路径上路段长度之和 (m)


@dataclass
class TLSInfo(Features):
    id: str
    node_ids: list[str]  # 被控制的路口
    incoming_edges: list[str]  # 进入路口的路段 (按 link index 第一次出现的顺序)
    outgoing_edges: list[str]  # 离开路口的路段
    connections: list[ConnectionInfo]  # 被控制的车道连接, 按 link index 排序 (不含人行道)
    movement_ids: list[str]  # '进口路段--转向' (排序), 与 obs['tls'][id]['movement_ids'] 相同
    downstream: list[TLSNeighbor] = field(default_factory=list)  # 车辆驶离后会到达的信号灯
    upstream: list[TLSNeighbor] = field(default_factory=list)  # 车辆从这些信号灯驶来


# ----------------------------------------------------------------------
_SPECIAL_EDGE_FUNCTIONS = ("internal", "crossing", "walkingarea")


def _is_special_edge(edge) -> bool:
    return (
        edge.getFunction() in _SPECIAL_EDGE_FUNCTIONS
        or edge.getFromNode() is None
        or edge.getToNode() is None
    )


def build_topology(net, max_search_edges: int = 20, *, with_internal=False):
    """从 sumolib.net.Net 中生成 nodes, edges, lanes, connections, tls

    Args:
        net: sumolib.net.readNet 读取的路网 (不包含路口内部的车道).
        max_search_edges (int): 搜索相邻信号灯时, 最多经过多少条路段.
    """
    nodes: dict[str, NodeInfo] = {}
    edges: dict[str, EdgeInfo] = {}
    lanes: dict[str, LaneInfo] = {}
    connections: list[ConnectionInfo] = []

    for node in net.getNodes():
        nodes[node.getID()] = NodeInfo(
            id=node.getID(),
            node_type=node.getType(),
            coord=tuple(node.getCoord()[:2]),
            shape=close_ring(node.getShape()),
            incoming_edges=[e.getID() for e in node.getIncoming() if not _is_special_edge(e)],
            outgoing_edges=[e.getID() for e in node.getOutgoing() if not _is_special_edge(e)],
        )

    for edge in net.getEdges():
        if _is_special_edge(edge) and not (with_internal and edge.getID().startswith(":")):
            continue
        lane_ids = [lane.getID() for lane in edge.getLanes()]
        edges[edge.getID()] = EdgeInfo(
            id=edge.getID(),
            from_node=edge.getFromNode().getID() if edge.getFromNode() else "",
            to_node=edge.getToNode().getID() if edge.getToNode() else "",
            lane_ids=lane_ids,
            length=edge.getLength(),
            max_speed=edge.getSpeed(),
            name=edge.getName() or "",
            edge_type=edge.getType() or "",
            priority=edge.getPriority(),
        )
        for lane in edge.getLanes():
            lanes[lane.getID()] = LaneInfo(
                id=lane.getID(),
                edge_id=edge.getID(),
                index=lane.getIndex(),
                length=lane.getLength(),
                width=lane.getWidth(),
                max_speed=lane.getSpeed(),
                shape=tuple(tuple(p[:2]) for p in lane.getShape()),
                allowed=tuple(sorted(lane.getPermissions())),
            )

    # 车道之间的连接, 由此得到路段 / 车道的上下游关系
    for edge in net.getEdges():
        if edge.getID() not in edges:
            continue
        info = edges[edge.getID()]
        for to_edge, conns in edge.getOutgoing().items():
            if to_edge.getID() not in edges:
                continue
            for conn in conns:
                from_lane = conn.getFromLane().getID()
                to_lane = conn.getToLane().getID()
                if from_lane not in lanes or to_lane not in lanes:
                    continue
                c = ConnectionInfo(
                    from_edge=edge.getID(),
                    to_edge=to_edge.getID(),
                    from_lane=from_lane,
                    to_lane=to_lane,
                    direction=conn.getDirection(),
                    via=conn.getViaLaneID() or "",
                    tls_id=conn.getTLSID() or "",
                    link_index=conn.getTLLinkIndex(),
                )
                connections.append(c)
                _append_unique(lanes[c.from_lane].next_lanes, c.to_lane)
                _append_unique(lanes[c.to_lane].prev_lanes, c.from_lane)
                if c.direction not in UTURNS or c.to_edge not in info.turns:  # 同一下游路段, 优先保留非掉头
                    info.turns[c.to_edge] = c.direction
            _append_unique(info.downstream_edges, to_edge.getID())
            _append_unique(edges[to_edge.getID()].upstream_edges, edge.getID())

    # 直接相连的路口
    for e in edges.values():
        if e.from_node != e.to_node:
            _append_unique(nodes[e.from_node].neighbors, e.to_node)
            _append_unique(nodes[e.to_node].neighbors, e.from_node)

    tls = _build_tls(net, nodes, edges, lanes, connections)
    _link_tls_neighbors(tls, nodes, edges, max_search_edges)
    return nodes, edges, lanes, connections, tls


def _build_tls(net, nodes, edges, lanes, connections) -> dict[str, TLSInfo]:
    tls: dict[str, TLSInfo] = {}
    by_tls: dict[str, list[ConnectionInfo]] = {}
    for c in connections:
        if (
            c.tls_id and c.link_index >= 0 and is_signal_lane(lanes[c.from_lane].allowed)
        ):  # 和信号灯模块一样, 不考虑人行道
            by_tls.setdefault(c.tls_id, []).append(c)

    for tls_obj in net.getTrafficLights():
        tls_id = tls_obj.getID()
        conns = sorted(by_tls.get(tls_id, []), key=lambda c: c.link_index)
        node_ids = list(dict.fromkeys(edges[c.from_edge].to_node for c in conns))
        if not node_ids and hasattr(tls_obj, "getEdges"):
            for edge in tls_obj.getEdges():
                if edge.getID() in edges:
                    _append_unique(node_ids, edges[edge.getID()].to_node)
        if not node_ids:
            node_ids = [
                node.getID() for node in net.getNodes() if node.getID() == tls_id and node.getID() in nodes
            ]
        tls[tls_id] = TLSInfo(
            id=tls_id,
            node_ids=node_ids,
            incoming_edges=list(dict.fromkeys(c.from_edge for c in conns)),
            outgoing_edges=list(dict.fromkeys(c.to_edge for c in conns)),
            connections=conns,
            movement_ids=movement_structure(
                [Link(c.from_edge, c.to_edge, c.from_lane, c.to_lane, c.via, c.direction) for c in conns]
            ).movement_ids,
        )
        for node_id in node_ids:
            nodes[node_id].tls_id = tls_id
    return tls


def _link_tls_neighbors(tls, nodes, edges, max_search_edges: int) -> None:
    """从每个信号灯的出口路段开始, 按路段长度做 Dijkstra 最短路搜索, 遇到另一个信号灯控制的路口就停止

    按距离而不是按路段数搜索: 路段数最少的路径不一定最短 (例如一条长路段与两条短路段).
    """
    for tls_id, info in tls.items():
        found: dict[str, TLSNeighbor] = {}
        # 堆中的元素: (距离, 路段, 经过的路段); 每条路段第一次出堆时就是到它的最短距离
        heap = [(edges[e].length, e, (e,)) for e in info.outgoing_edges]
        heapq.heapify(heap)
        best_hops: dict[str, int] = {}
        while heap:
            distance, edge_id, path = heapq.heappop(heap)
            hops = len(path)
            if best_hops.get(edge_id, max_search_edges + 1) <= hops:
                continue
            best_hops[edge_id] = hops
            other = nodes[edges[edge_id].to_node].tls_id
            if other and other != tls_id:  # 到达相邻的信号灯, 第一次到达时距离最短
                if other not in found:
                    found[other] = TLSNeighbor(tls_id=other, edges=path, distance=distance)
                continue
            if other == tls_id and edges[edge_id].from_node not in info.node_ids:
                continue  # 绕了一圈回到自己
            if hops >= max_search_edges:  # 太远, 不再认为是相邻
                continue
            # 一个信号灯控制多个路口时 (joined tls), 路口之间的路段继续向下游搜索
            for nxt in edges[edge_id].downstream_edges:
                if (
                    best_hops.get(nxt, max_search_edges + 1) <= hops + 1
                    or edges[edge_id].turns.get(nxt) in UTURNS
                ):  # 不走掉头
                    continue
                heapq.heappush(heap, (distance + edges[nxt].length, nxt, path + (nxt,)))
        info.downstream = sorted(found.values(), key=lambda n: n.distance)

    # 上游 = 下游关系反过来
    for tls_id, info in tls.items():
        for n in info.downstream:
            tls[n.tls_id].upstream.append(TLSNeighbor(tls_id=tls_id, edges=n.edges, distance=n.distance))
    for info in tls.values():
        info.upstream.sort(key=lambda n: n.distance)


def _append_unique(items: list[str], value: str) -> None:
    if value not in items:
        items.append(value)
