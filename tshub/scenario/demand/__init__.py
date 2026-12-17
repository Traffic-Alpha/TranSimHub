"""
@Author: WANG Maonan
@Date: 2023-08-30 19:26:40
@Description: 交通需求与事件路线生成 (.trip.xml / .turndefs.xml / .rou.xml):

    from tshub.scenario.demand import build_routes, build_od_routes, write_trips, write_turndef
    files = build_routes(net_file, intervals, edge_flow, turn_ratios, veh_type, output_route="vehicle.rou.xml")

各文件:
    routes.py         高层构建入口: build_routes (转向比+jtrrouter), build_od_routes (OD+duarouter), build_person_routes
    trips.py          写出车辆 / 行人 .trip.xml: write_trips, write_person_trips
    turndef.py        一步写出转向比 .turndefs.xml: write_turndef
    events.py         写出特殊交通事件 .rou.xml: make_events, read_lengths, write_event_routes
    interpolation.py  分段流量/转向比展开与平滑插值: expand_series, interpolate_values, repeat_values, plot_interpolation
LastEditTime: 2026-12-11
"""

from tshub.scenario.demand.interpolation import (
    expand_series,
    interpolate_values,
    plot_interpolation,
    repeat_values,
)
from tshub.scenario.demand.routes import (
    RouteFiles,
    build_od_routes,
    build_person_routes,
    build_routes,
    run_router,
)
from tshub.scenario.demand.trips import normalize_weights, write_person_trips, write_trips
from tshub.scenario.demand.turndef import write_turndef
from tshub.scenario.events.routes import KINDS as EVENT_KINDS
from tshub.scenario.events.routes import make_events, read_crossings, read_lengths, write_event_routes

__all__ = [
    "EVENT_KINDS",
    "RouteFiles",
    "build_od_routes",
    "build_person_routes",
    "build_routes",
    "expand_series",
    "interpolate_values",
    "make_events",
    "normalize_weights",
    "plot_interpolation",
    "read_crossings",
    "read_lengths",
    "repeat_values",
    "run_router",
    "write_event_routes",
    "write_person_trips",
    "write_trips",
    "write_turndef",
]
