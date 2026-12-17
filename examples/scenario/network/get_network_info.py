"""
读取静态路网 (路口 / 路段 / 车道 / 建筑与层数)
此处直接从文件读取。在线仿真可以通过任务实例的 .network 属性访问静态路网。
"""

from pathlib import Path

from tshub import Scenario

HERE = Path(__file__).resolve().parent
scene = Scenario.load(HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml")
network = scene.network

# 1. 路段: 起终点路口, 车道, 上下游路段与转向
edge = next(e for e in network.edges.values() if e.downstream_edges)
print(
    f"edge {edge.id}: {edge.from_node} -> {edge.to_node}, {edge.num_lanes} lanes, "
    f'{edge.length:.1f} m, {edge.max_speed:.1f} m/s, name="{edge.name}"'
)
print(f"  downstream (转向): {edge.turns}")

# 2. 车道: 中心线, 宽度, 允许的车辆类型, 下游车道; 边界多边形由中心线和宽度得到
lane = network.lanes[edge.lane_ids[0]]
print(
    f"lane {lane.id}: width={lane.width} m, next={lane.next_lanes}, "
    f"polygon has {len(network.lane_polygon(lane.id))} points"
)

# 3. 路口: 进出路段, 相邻路口, 所属信号灯
node = network.nodes[edge.to_node]
print(
    f"node {node.id} ({node.node_type}): in={node.incoming_edges}, out={node.outgoing_edges}, "
    f'neighbors={node.neighbors}, traffic_light="{node.tls_id}"'
)

# 4. 建筑与层数
levels = [b.levels for b in network.buildings.values()]
print(f"{len(network.buildings)} buildings, levels min={min(levels)}, max={max(levels)}")
