"""
写出车辆 .trip.xml 文件
"""

from pathlib import Path

from tshub.scenario.demand import write_trips

HERE = Path(__file__).resolve().parent

write_trips(
    intervals=[5, 10, 15],
    flow_per_minute={
        "edge_1": [10, 5, 7],
        "edge_2": [21, 15, 2],
        "edge_3": [2, 12, 3],
    },
    veh_type={
        "ego": {"color": "26, 188, 156", "probability": 0.3},
        "background": {"color": "155, 89, 182", "probability": 0.7},
    },
    output_file=HERE / "_outputs/test.trip.xml",
    seed=777,
)
