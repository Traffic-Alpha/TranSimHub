"""
根据进口流量与转向比构建车辆 .rou.xml 路线文件
"""

from pathlib import Path

from tshub import Scenario
from tshub.scenario.demand import build_routes

HERE = Path(__file__).resolve().parent

sumo_net = Scenario.load(HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml").net_file

build_routes(
    net_file=sumo_net,
    intervals=[5, 10, 15],
    edge_flow_per_minute={
        "65040946#0": [8, 8, 8],
        "24242838#0": [8, 8, 8],
        "1152723807": [7, 7, 7],
        "-32938173#2": [7, 7, 7],
        "-1147648945#1": [10, 10, 13],
        "-1152723815": [10, 10, 7],
        "-1105574288#1": [10, 10, 9],
        "-23755718#2": [10, 10, 7],
    },
    turn_ratios={
        ("24242838#0", "24242838#5"): [0.7, 0.7, 0.8],
        ("24242838#5", "1105574288#0"): [0.9, 0.9, 0.9],
    },
    veh_type={
        "ego": {"color": "26, 188, 156", "accel": 1, "decel": 1, "probability": 0.3},
        "background": {"color": "155, 89, 182", "maxSpeed": 15, "probability": 0.7},
    },
    output_trip=HERE / "_outputs/testflow.trip.xml",
    output_turndef=HERE / "_outputs/testflow.turndefs.xml",
    output_route=HERE / "_outputs/testflow.rou.xml",
    interpolate_flow=False,
    interpolate_turndef=False,
)
