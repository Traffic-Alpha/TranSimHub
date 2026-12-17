"""
一步写出转向比 .turndefs.xml 文件
"""

from pathlib import Path

from tshub import Scenario
from tshub.scenario.demand import write_turndef

HERE = Path(__file__).resolve().parent

sumo_net = Scenario.load(HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml").net_file
write_turndef(
    net_file=sumo_net,
    intervals=[5, 10, 15],
    turn_ratios={
        ("24242838#0", "24242838#5"): [0.7, 0.7, 0.8],
        ("24242838#5", "1105574288#0"): [0.9, 0.9, 0.9],
    },
    output_file=HERE / "_outputs/test.turndefs.xml",
)
