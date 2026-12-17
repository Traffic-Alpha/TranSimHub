"""
获得 edge in 和 out 的连接信息
"""

from pathlib import Path

from tshub import Scenario
from tshub.scenario.network import get_edge_connections
from tshub.sim.utils.log import dict_to_str

HERE = Path(__file__).resolve().parent
sumo_net = Scenario.load(HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml").net_file

edge_info = get_edge_connections(net=sumo_net, edge_id="24242838#0")
print(f"SIM: \n{dict_to_str(edge_info)}.")
