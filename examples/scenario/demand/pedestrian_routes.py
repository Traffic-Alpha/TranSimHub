"""
同时构建车辆与行人的 .rou.xml 路线文件
"""

from pathlib import Path

from tshub import Scenario
from tshub.scenario.demand import build_routes

HERE = Path(__file__).resolve().parent

sumo_net = Scenario.load(HERE.parents[1] / "sample_scenes/single_junction/scene.tshub.yaml").net_file

build_routes(
    net_file=sumo_net,
    intervals=[5, 10, 15],
    edge_flow_per_minute={
        "gsndj_s4": [15, 15, 15],
        "gsndj_n7": [15, 15, 15],
        "29257863#2": [7, 7, 7],
        "161701303#7.248": [7, 7, 7],
    },
    turn_ratios={
        ("gsndj_s4", "161701303#10"): [0.2, 0.2, 0.3],
    },
    veh_type={
        "ego": {"color": "26, 188, 156", "probability": 0.3, "length": 4.5},
        "background": {"color": "155, 89, 182", "maxSpeed": 15, "probability": 0.7, "length": 4.5},
    },
    walk_flow_per_minute={
        ("gsndj_s4", "gsndj_s5"): [20, 30, 50],
        ("gsndj_n7", "gsndj_n6"): [20, 30, 50],
        ("29257863#2", "29257863#5"): [20, 30, 50],
    },
    walkfactor=0.5,
    output_trip=HERE / "_outputs/testflow.trip.xml",
    output_turndef=HERE / "_outputs/testflow.turndefs.xml",
    output_route=HERE / "_outputs/vehicle.rou.xml",
    output_person_trip=HERE / "_outputs/pedestrian.trip.xml",
    output_person_route=HERE / "_outputs/pedestrian.rou.xml",
    interpolate_flow=False,
    interpolate_turndef=False,
    interpolate_walkflow=False,
)
