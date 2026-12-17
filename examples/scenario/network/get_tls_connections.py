"""
获得多个信号灯路口的受控车道连接 (直接读取 .net.xml, 无需启动 TraCI)
"""

from pathlib import Path

from tshub import Scenario
from tshub.scenario.network import get_tls_connections
from tshub.sim.utils.log import dict_to_str

HERE = Path(__file__).resolve().parent
sumo_net = Scenario.load(HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml").net_file

junctions = ["25663405", "25663436", "25663407"]
results = get_tls_connections(sumo_net, tls_ids=junctions)
print(dict_to_str(results))
