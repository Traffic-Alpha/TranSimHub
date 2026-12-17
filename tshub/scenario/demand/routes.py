"""
@Author: WANG Maonan
@Date: 2023-08-30 19:26:40
@Description: 调用 SUMO jtrrouter / duarouter 构建车辆与行人 .rou.xml 路线文件.
LastEditTime: 2026-12-11
"""

import logging
import subprocess
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import sumolib

from tshub.scenario.demand.interpolation import expand_series
from tshub.scenario.demand.trips import EdgePair, write_person_trips, write_trips
from tshub.scenario.demand.turndef import write_turndef

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class RouteFiles:
    """build_routes / build_od_routes 生成的文件路径集合."""

    route: Path
    trip: Path
    turndef: Path | None = None
    person_route: Path | None = None
    person_trip: Path | None = None


def run_router(router: str, args: Sequence[str], output_route: str | Path) -> Path:
    """调用 SUMO router (``jtrrouter`` / ``duarouter``) 生成 ``output_route``, 失败时抛出 RuntimeError."""
    out_path = Path(output_route)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    binary = sumolib.checkBinary(router)
    result = subprocess.run(
        [binary, *(str(a) for a in args), "-o", str(out_path), "--no-warnings"],
        capture_output=True,
        shell=False,
    )
    stderr_text = result.stderr.decode(errors="replace").strip()
    if result.returncode != 0:
        if stderr_text:
            logger.error(stderr_text)
        raise RuntimeError(f"{router} 生成 route 文件失败, 请检查输入 trip / turndef 文件。")
    if stderr_text:
        logger.warning(f"SIM: {router} 产生警告:\n{stderr_text}")
    logger.info(f"SIM: {router} 生成 route 文件成功, {out_path}.")
    return out_path


def build_person_routes(
    net_file: str | Path,
    intervals: Sequence[int],
    walk_flow_per_minute: Mapping[EdgePair, Sequence[float]],
    output_route: str | Path = "pedestrian.rou.xml",
    output_trip: str | Path | None = None,
    walkfactor: float = 0.7,
    interpolate: bool = False,
    random_flow: bool = True,
    seed: int = 777,
) -> Path:
    """生成行人 ``.rou.xml`` 路线文件 (``personFlow`` + ``duarouter``)."""
    out_path = Path(output_route)
    trip_path = (
        Path(output_trip) if output_trip is not None else out_path.with_name(f"_{out_path.stem}.trip.xml")
    )
    minute_intervals, walk_flows = expand_series(walk_flow_per_minute, intervals, smooth=interpolate)
    write_person_trips(minute_intervals, walk_flows, trip_path)
    args = [
        "-n",
        str(net_file),
        "--route-files",
        str(trip_path),
        "--seed",
        str(seed),
        "--persontrip.walkfactor",
        str(walkfactor),
    ]
    if random_flow:
        args.append("--randomize-flows")
    return run_router("duarouter", args, out_path)


def build_routes(
    net_file: str | Path,
    intervals: Sequence[int],
    edge_flow_per_minute: Mapping[str, Sequence[float]],
    turn_ratios: Mapping[EdgePair, Sequence[float]],
    veh_type: Mapping[str, Mapping[str, Any]],
    output_route: str | Path = "vehicle.rou.xml",
    output_trip: str | Path | None = None,
    output_turndef: str | Path | None = None,
    walk_flow_per_minute: Mapping[EdgePair, Sequence[float]] | None = None,
    output_person_route: str | Path | None = None,
    output_person_trip: str | Path | None = None,
    walkfactor: float = 0.7,
    interpolate_flow: bool = False,
    interpolate_turndef: bool = False,
    interpolate_walkflow: bool = False,
    random_flow: bool = True,
    seed: int = 777,
) -> RouteFiles:
    """根据进口流量与转向比构建车辆 (及可选行人) ``.rou.xml`` (``jtrrouter``)."""
    out_route = Path(output_route)
    trip_path = Path(output_trip) if output_trip is not None else out_route.with_name("_vehicle.trip.xml")
    turndef_path = (
        Path(output_turndef) if output_turndef is not None else out_route.with_name("_vehicle.turndefs.xml")
    )

    minute_intervals, flow_info = expand_series(edge_flow_per_minute, intervals, smooth=interpolate_flow)
    _, turn_info = expand_series(turn_ratios, intervals, smooth=interpolate_turndef)

    person_route_path: Path | None = None
    person_trip_path: Path | None = None
    if walk_flow_per_minute is not None:
        p_out = (
            Path(output_person_route)
            if output_person_route is not None
            else out_route.with_name("pedestrian.rou.xml")
        )
        p_trip = (
            Path(output_person_trip)
            if output_person_trip is not None
            else p_out.with_name("_pedestrian.trip.xml")
        )
        person_route_path = build_person_routes(
            net_file=net_file,
            intervals=intervals,
            walk_flow_per_minute=walk_flow_per_minute,
            output_route=p_out,
            output_trip=p_trip,
            walkfactor=walkfactor,
            interpolate=interpolate_walkflow,
            random_flow=random_flow,
            seed=seed,
        )
        person_trip_path = p_trip

    write_trips(minute_intervals, flow_info, veh_type, trip_path, seed=seed)
    write_turndef(net_file, minute_intervals, turn_info, turndef_path)
    run_router(
        "jtrrouter",
        [
            "-n",
            str(net_file),
            "--route-files",
            str(trip_path),
            "--turn-ratio-files",
            str(turndef_path),
            "--accept-all-destinations",
            "true",
            "--seed",
            str(seed),
            "--randomize-flows",
            str(random_flow).lower(),
            "--departlane",
            "best",
        ],
        out_route,
    )
    return RouteFiles(
        route=out_route,
        trip=trip_path,
        turndef=turndef_path,
        person_route=person_route_path,
        person_trip=person_trip_path,
    )


def build_od_routes(
    net_file: str | Path,
    intervals: Sequence[int],
    od_flow_per_minute: Mapping[EdgePair, Sequence[float]],
    veh_type: Mapping[str, Mapping[str, Any]],
    output_route: str | Path = "vehicle.rou.xml",
    output_trip: str | Path | None = None,
    walk_flow_per_minute: Mapping[EdgePair, Sequence[float]] | None = None,
    output_person_route: str | Path | None = None,
    output_person_trip: str | Path | None = None,
    walkfactor: float = 0.7,
    interpolate_flow: bool = False,
    interpolate_walkflow: bool = False,
    random_flow: bool = True,
    seed: int = 777,
) -> RouteFiles:
    """根据 OD 流量矩阵构建车辆 (及可选行人) ``.rou.xml`` (``duarouter``)."""
    out_route = Path(output_route)
    trip_path = Path(output_trip) if output_trip is not None else out_route.with_name("_vehicle.trip.xml")

    minute_intervals, flow_info = expand_series(od_flow_per_minute, intervals, smooth=interpolate_flow)

    person_route_path: Path | None = None
    person_trip_path: Path | None = None
    if walk_flow_per_minute is not None:
        p_out = (
            Path(output_person_route)
            if output_person_route is not None
            else out_route.with_name("pedestrian.rou.xml")
        )
        p_trip = (
            Path(output_person_trip)
            if output_person_trip is not None
            else p_out.with_name("_pedestrian.trip.xml")
        )
        person_route_path = build_person_routes(
            net_file=net_file,
            intervals=intervals,
            walk_flow_per_minute=walk_flow_per_minute,
            output_route=p_out,
            output_trip=p_trip,
            walkfactor=walkfactor,
            interpolate=interpolate_walkflow,
            random_flow=random_flow,
            seed=seed,
        )
        person_trip_path = p_trip

    write_trips(minute_intervals, flow_info, veh_type, trip_path, seed=seed)
    run_router(
        "duarouter",
        [
            "-n",
            str(net_file),
            "--route-files",
            str(trip_path),
            "--seed",
            str(seed),
            "--randomize-flows",
            str(random_flow).lower(),
            "--departlane",
            "random",
        ],
        out_route,
    )
    return RouteFiles(
        route=out_route,
        trip=trip_path,
        person_route=person_route_path,
        person_trip=person_trip_path,
    )
