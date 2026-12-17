"""
@Author: WANG Maonan
@Date: 2023-09-22 14:09:07
@Description: 静态路网 RoadNetwork, 只读取一次, 不需要启动 SUMO
+ 拓扑: nodes / edges / lanes / connections / tls, 见 topology.py;
+ 建筑: buildings (提供 poly_file 时), 见 buildings.py.
可通过 Scenario.network 或 TSHub 实例的 network 属性读取静态路网。
每一步变化的交通状态 (车辆, 信号灯, 车道排队等) 在 obs 中, 两者通过 id 关联.

例如多路口信号灯控制:
    network.tls['J1'].downstream     # 下游相邻的信号灯, 以及经过的路段和距离
    ids, adj = network.tls_adjacency() # 信号灯的邻接矩阵, 可以直接用于 GNN
LastEditTime: 2026-11-25
"""

import logging
from dataclasses import dataclass
from typing import Any

import numpy as np
import sumolib

from tshub.scenario.network.buildings import BuildingInfo, load_buildings
from tshub.scenario.network.geometry import Shape, lane_boundary
from tshub.scenario.network.topology import (
    ConnectionInfo,
    EdgeInfo,
    LaneInfo,
    NodeInfo,
    TLSInfo,
    TLSNeighbor,
    build_topology,
)

logger = logging.getLogger(__name__)


@dataclass
class NetworkConfig:
    """静态路网 (拓扑、车道和路口几何、建筑)，通过任务的 network 属性访问"""

    with_internal: bool = False
    poly_file: str | None = None  # 建筑等多边形
    osm_file: str | None = None  # 原始 osm 文件, 用于补充建筑层数


class RoadNetwork:
    def __init__(
        self,
        net_file: str,
        poly_file: str | None = None,
        osm_file: str | None = None,
        with_internal: bool = False,
    ) -> None:
        """
        Args:
            net_file (str): SUMO 路网文件 (*.net.xml).
            poly_file (str, optional): 建筑等多边形 (*.poly.xml).
            osm_file (str, optional): 原始 osm 文件, 用于补充建筑层数.
        """
        self.net_file = net_file
        net = sumolib.net.readNet(net_file, withInternal=with_internal)
        self.offset: tuple[float, float] = tuple(net.getLocationOffset())  # SUMO 坐标 = 原始坐标 + offset

        self.nodes: dict[str, NodeInfo]
        self.edges: dict[str, EdgeInfo]
        self.lanes: dict[str, LaneInfo]
        self.connections: list[ConnectionInfo]
        self.tls: dict[str, TLSInfo]
        self.nodes, self.edges, self.lanes, self.connections, self.tls = build_topology(
            net, with_internal=with_internal
        )
        if not self.nodes and not self.edges:
            self.boundary: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
        else:
            self.boundary = tuple(net.getBoundary())  # (x_min, y_min, x_max, y_max)

        if osm_file is not None and not poly_file:
            logger.warning("SIM: osm_file 已提供但未提供 poly_file, 跳过建筑层数加载.")
        self.buildings: dict[str, BuildingInfo] = load_buildings(poly_file, osm_file) if poly_file else {}
        logger.info(
            f"SIM: Network {len(self.nodes)} nodes, {len(self.edges)} edges, "
            f"{len(self.lanes)} lanes, {len(self.tls)} tls, {len(self.buildings)} buildings."
        )

    @classmethod
    def from_config(cls, net_file: str, config) -> "RoadNetwork":
        """根据 NetworkConfig 创建"""
        return cls(
            net_file, poly_file=config.poly_file, osm_file=config.osm_file, with_internal=config.with_internal
        )

    # ------------------------------------------------------------------
    # 拓扑查询
    # ------------------------------------------------------------------
    def downstream_edges(self, edge_id: str) -> list[str]:
        """经过路段终点的路口后可以到达的路段"""
        return list(self.edges[edge_id].downstream_edges)

    def upstream_edges(self, edge_id: str) -> list[str]:
        """可以驶入这个路段的路段"""
        return list(self.edges[edge_id].upstream_edges)

    def neighbor_nodes(self, node_id: str) -> list[str]:
        """通过一条路段直接相连的路口"""
        return list(self.nodes[node_id].neighbors)

    def tls_neighbors(self, tls_id: str, direction: str = "both") -> list[TLSNeighbor]:
        """相邻的信号灯

        Args:
            direction (str): 'downstream' (车辆驶离后到达), 'upstream' (车辆从这里驶来) 或 'both'.
        """
        info = self.tls[tls_id]
        if direction == "downstream":
            return list(info.downstream)
        if direction == "upstream":
            return list(info.upstream)
        if direction == "both":
            return list(info.downstream) + list(info.upstream)
        raise ValueError(f"direction 需要是 'downstream', 'upstream' 或 'both', 现在是 {direction}.")

    def tls_adjacency(
        self, tls_ids: list[str] | None = None, directed: bool = False, weighted: bool = False
    ) -> tuple[list[str], np.ndarray]:
        """信号灯之间的邻接矩阵, adj[i, j] 表示 tls_ids[i] 的下游是 tls_ids[j]

        Args:
            tls_ids (List[str], optional): 矩阵的行列顺序, 默认是路网中所有的信号灯.
            directed (bool): False 时矩阵是对称的 (上下游都算相邻).
            weighted (bool): True 时数值为两个信号灯之间的距离 (m), 否则为 0/1.
        """
        ids = list(self.tls) if tls_ids is None else list(tls_ids)
        if len(set(ids)) != len(ids):
            raise ValueError(f"tls_ids 不能包含重复项: {ids}.")
        index = {tls_id: i for i, tls_id in enumerate(ids)}
        adj = np.zeros((len(ids), len(ids)), dtype=float)
        seen = np.zeros((len(ids), len(ids)), dtype=bool)
        for tls_id in ids:
            for n in self.tls[tls_id].downstream:
                if n.tls_id not in index:
                    continue
                i, j = index[tls_id], index[n.tls_id]
                value = float(n.distance) if weighted else 1.0
                # 无向时 i -> j 与 j -> i 写入同一对元素, 两个方向的距离不同时取较短的 (与处理顺序无关, 矩阵对称)
                for a, b in [(i, j)] if directed else [(i, j), (j, i)]:
                    if not seen[a, b] or value < adj[a, b]:
                        adj[a, b] = value
                        seen[a, b] = True
        return ids, adj

    # ------------------------------------------------------------------
    # 几何
    # ------------------------------------------------------------------
    def lane_polygon(self, lane_id: str) -> Shape:
        """车道的边界多边形 (由中心线和宽度得到)"""
        lane = self.lanes[lane_id]
        return lane_boundary(lane.shape, lane.width)

    def as_dict(self) -> dict[str, Any]:
        """全部的静态信息, 方便保存为 json"""
        return {
            "offset": self.offset,
            "boundary": self.boundary,
            "nodes": {k: v.get_features() for k, v in self.nodes.items()},
            "edges": {k: v.get_features() for k, v in self.edges.items()},
            "lanes": {k: v.get_features() for k, v in self.lanes.items()},
            "connections": [c.get_features() for c in self.connections],
            "tls": {k: v.get_features() for k, v in self.tls.items()},
            "buildings": {k: v.get_features() for k, v in self.buildings.items()},
        }
