"""
写出信号灯输出 (SaveTLSStates / SaveTLSProgram / ...) 的 .add.xml 文件
"""

from pathlib import Path

from tshub import Scenario
from tshub.scenario.detectors import write_tls_outputs

HERE = Path(__file__).resolve().parent

sumo_net = Scenario.load(HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml").net_file
write_tls_outputs(
    net_file=sumo_net,
    output_file=HERE / "_outputs/tls.add.xml",
)
