"""
根据 OD 流量矩阵构建车辆 .rou.xml 路线文件
"""

from pathlib import Path

from tshub import Scenario
from tshub.scenario.demand import build_od_routes

HERE = Path(__file__).resolve().parent

sumo_net = Scenario.load(HERE.parents[1] / "sample_scenes/osm_berlin/scene.tshub.yaml").net_file

build_od_routes(
    net_file=sumo_net,
    intervals=[5, 10, 15],
    od_flow_per_minute={
        ("24242838#0", "-1152723807"): [15, 15, 15],
        ("65040946#0", "-24242838#4"): [10, 10, 10],
    },
    veh_type={
        "ego": {"color": "26, 188, 156", "accel": 1, "decel": 1, "probability": 0.3},
        "background": {"color": "155, 89, 182", "maxSpeed": 15, "probability": 0.7},
    },
    output_trip=HERE / "_outputs/testflow.trip.xml",
    output_route=HERE / "_outputs/testflow.rou.xml",
    interpolate_flow=False,
)
