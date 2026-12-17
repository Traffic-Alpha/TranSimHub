"""
多路口信号灯控制需要的拓扑关系 (以 osm_berlin 为例: 6 个相连的信号灯路口)
+ 每个信号灯控制的路口, 进口路段, movement (与 obs['traffic_light'] 中的 movement_ids 一致);
+ 上游 / 下游相邻的信号灯, 中间经过的路段与距离 (没有信号灯的路口会被跳过);
+ 信号灯的邻接矩阵, 可以直接作为图神经网络 (GNN) 的输入, 或者用于选择邻居的观测.
"""

from pathlib import Path

from tshub import Scenario

HERE = Path(__file__).resolve().parent
scene = Scenario.load(HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml")
network = scene.network

for tls_id, tls in network.tls.items():
    print(f"{tls_id}: nodes={tls.node_ids}, incoming={tls.incoming_edges}")
    print(f"  movements={tls.movement_ids}")
    for n in tls.downstream:  # 车辆驶离 tls_id 后会到达的信号灯
        print(f"  downstream {n.tls_id}: via {n.edges}, {n.distance:.1f} m")
    for n in tls.upstream:  # 驶入 tls_id 的车辆来自这些信号灯
        print(f"  upstream   {n.tls_id}: via {n.edges}, {n.distance:.1f} m")

# 邻接矩阵: adj[i, j] = 1 表示 ids[i] 与 ids[j] 相邻; weighted=True 时为距离 (m)
ids, adj = network.tls_adjacency()
print(f"tls order {ids}\n{adj}")
ids, dist = network.tls_adjacency(weighted=True, directed=True)
print(f"directed distance (row -> column)\n{dist}")
