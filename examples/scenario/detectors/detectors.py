"""
为指定路网与信号灯路口写出 E1 / E1_internal / E2 / E3 探测器 .add.xml (直接读取 .net.xml, 无需启动 TraCI)
"""

from pathlib import Path

from tshub import Scenario
from tshub.scenario.detectors import write_detectors

HERE = Path(__file__).resolve().parent

net_file = Scenario.load(HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml").net_file
write_detectors(
    source=net_file,
    output_dir=HERE / "_outputs/detectors",
    tls_ids=["25663405", "25663436", "25663407", "25663429", "25663423", "25663426"],
    detectors={"e1": {}, "e1_internal": {}, "e2": {"detector_length": 30}, "e3": {}},
)
