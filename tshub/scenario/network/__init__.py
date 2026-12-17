"""
@Author: WANG Maonan
@Date: 2023-09-22 14:03:37
@Description: 静态路网 (只读一次, 仿真过程中不变)
+ RoadNetwork: 路网的拓扑 (路口, 路段, 车道, 连接, 信号灯与相邻信号灯), 几何, 建筑;
+ 动态的交通状态 (车辆, 信号灯相位, 车道排队等) 在 tshub.sim 中, 每一步写入 obs.
LastEditTime: 2026-11-25
"""

from tshub.scenario.network.buildings import BuildingInfo
from tshub.scenario.network.model import NetworkConfig, RoadNetwork
from tshub.scenario.network.movements import Link, Movements, is_signal_lane, movement_structure
from tshub.scenario.network.queries import get_edge_connections, get_tls_connections, get_tls_ids
from tshub.scenario.network.topology import ConnectionInfo, EdgeInfo, LaneInfo, NodeInfo, TLSInfo, TLSNeighbor

__all__ = [
    "BuildingInfo",
    "ConnectionInfo",
    "EdgeInfo",
    "LaneInfo",
    "Link",
    "Movements",
    "NetworkConfig",
    "NodeInfo",
    "RoadNetwork",
    "TLSInfo",
    "TLSNeighbor",
    "get_edge_connections",
    "get_tls_connections",
    "get_tls_ids",
    "is_signal_lane",
    "movement_structure",
]
