"""Signal connections queried from a running road simulation."""

from collections.abc import Sequence
from typing import Any

from tshub.scenario.network.movements import is_signal_lane


def live_tls_connections(
    sumo: Any,
    tls_ids: Sequence[str] | None = None,
    keep_connection: bool = False,
) -> dict[str, list[list[Any]]]:
    target_ids = list(tls_ids) if tls_ids is not None else list(sumo.trafficlight.getIDList())
    result: dict[str, list[list[Any]]] = {}
    for tls_id in target_ids:
        lane2lane_direction: dict[tuple, str] = {}
        for lane_id in sumo.trafficlight.getControlledLanes(tls_id):
            for lanelink in sumo.lane.getLinks(lane_id):
                key = (lane_id, lanelink[0])
                if key not in lane2lane_direction:
                    lane2lane_direction[key] = lanelink[-2]

        rows: list[list[Any]] = []
        for connection in sumo.trafficlight.getControlledLinks(tls_id):
            if not connection:
                if keep_connection:
                    rows.append([None, None, None, None, None, None, None])
                continue
            added = False
            for from_lane, to_lane, via_lane in connection:
                if not is_signal_lane(sumo.lane.getAllowed(from_lane)):
                    continue
                direction = lane2lane_direction.get((from_lane, to_lane))
                if direction is None:
                    continue
                rows.append(
                    [
                        sumo.lane.getEdgeID(from_lane),
                        sumo.lane.getEdgeID(to_lane),
                        from_lane,
                        to_lane,
                        via_lane,
                        direction,
                        sumo.lane.getLength(from_lane),
                    ]
                )
                added = True
                if keep_connection:
                    break
            if keep_connection and not added:
                rows.append([None, None, None, None, None, None, None])
        result[tls_id] = rows
    return result
