"""
用 matplotlib 画出车道、路口和建筑 (建筑按层数着色)
"""

from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

from tshub import Scenario

HERE = Path(__file__).resolve().parent
scene = Scenario.load(HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml")
network = scene.network

fig, ax = plt.subplots(figsize=(10, 10))
buildings = [b for b in network.buildings.values() if len(b.shape) > 2]
collection = PolyCollection([b.shape for b in buildings], cmap="cool", alpha=0.6)
collection.set_array([b.levels for b in buildings])
ax.add_collection(collection)
fig.colorbar(collection, ax=ax, label="building levels")
ax.add_collection(
    PolyCollection([network.lane_polygon(lane_id) for lane_id in network.lanes], facecolor="gray")
)
ax.add_collection(
    PolyCollection([n.shape for n in network.nodes.values() if len(n.shape) > 2], facecolor="dimgray")
)
# 信号灯之间的相邻关系画成红线
for tls in network.tls.values():
    x0, y0 = network.nodes[tls.node_ids[0]].coord
    for n in tls.downstream:
        x1, y1 = network.nodes[network.tls[n.tls_id].node_ids[0]].coord
        ax.plot([x0, x1], [y0, y1], color="red", linewidth=1)
ax.autoscale()
ax.set_aspect("equal")
output = HERE / "_outputs"
output.mkdir(exist_ok=True)
fig.savefig(output / "network.png", dpi=200)
