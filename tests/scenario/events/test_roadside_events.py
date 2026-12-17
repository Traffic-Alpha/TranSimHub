"""Check event behaviour on the sample SUMO network."""

import shutil
import subprocess
import sys
import unittest
from collections import defaultdict
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import pytest
import sumolib

from tests import JUNCTION
from tshub.scenario.events.routes import (
    KINDS,
    MOVING,
    make_events,
    read_lengths,
    write_event_routes,
)

NET = JUNCTION.root / "network/single_junction.net.xml"
SUMO = shutil.which("sumo", path=str(Path(sys.executable).parent)) or shutil.which("sumo")


class RoadsideTests(unittest.TestCase):
    def test_inspection_is_only_a_vehicle(self):
        self.assertNotIn("inspection", KINDS)
        with self.assertRaisesRegex(ValueError, "inspection"):
            make_events(NET, 1, kinds=("inspection",))

    def test_left_hand_temporary_stops_at_the_kerb(self):
        with TemporaryDirectory() as tmp:
            network = ET.parse(NET)
            network.getroot().set("lefthand", "true")
            path = Path(tmp) / "left.net.xml"
            network.write(path)
            net = sumolib.net.readNet(str(path))
            events = make_events(path, count=3, kinds=("temporary_stop",))
            self.assertTrue(events)
            for event in events:
                lanes = net.getEdge(event["edge"]).getLanes()
                self.assertEqual(
                    event["lanes"],
                    [
                        max(
                            lane.getIndex()
                            for lane in lanes
                            if lane.allows("passenger") and lane.getLength() >= 70
                        )
                    ],
                )

    def test_roadworks_directions_and_gaps(self):
        lengths = read_lengths()
        net = sumolib.net.readNet(str(NET))
        directions = set()
        for seed in range(4):
            args = dict(count=4, seed=seed, kinds=("roadworks",), lengths=lengths)
            original = make_events(NET, **args)
            updated = make_events(NET, **args, maintenance=True)
            self.assertEqual([e["edge"] for e in original], [e["edge"] for e in updated])
            for event in updated:
                trucks = [item for item in event["items"] if item[2].startswith("maintenance_")]
                self.assertEqual(len(trucks), 1)
                lane, front, kind = trucks[0]
                directions.add(kind)
                other = lane + (1 if kind == "maintenance_left" else -1)
                self.assertNotIn(other, event["lanes"])
                self.assertTrue(net.getEdge(event["edge"]).getLane(other).allows("passenger"))
                for i, pos, prop in event["items"]:
                    if i == lane and prop != kind:
                        self.assertTrue(pos <= front - lengths[kind] or pos - lengths[prop] >= front)
        self.assertEqual(directions, {"maintenance_left", "maintenance_right"})

    def test_departure_order_and_motion(self):
        events = [make_events(NET, 1, seed=5, kinds=(kind,))[0] for kind in MOVING]
        events += make_events(NET, 1, kinds=("roadworks",))
        with TemporaryDirectory() as folder:
            path = write_event_routes(events, Path(folder) / "events.rou.xml", begin=7, end=60)
            vehicles = ET.parse(path).getroot().findall("vehicle")
        times = [float(v.get("depart")) for v in vehicles]
        self.assertEqual(times, sorted(times))
        for vehicle in vehicles:
            kind = vehicle.get("type")
            stop = vehicle.find("stop")
            if kind in MOVING:
                self.assertIsNone(vehicle.get("insertionChecks"))
                self.assertEqual(stop is not None, kind == "temporary_stop")
                if kind == "emergency_vehicle":
                    self.assertEqual(len(vehicle.find("route").get("edges").split()), 2)
            else:
                self.assertEqual(vehicle.get("arrivalPos"), stop.get("endPos"))

    @unittest.skipUnless(SUMO, "SUMO executable unavailable")
    @pytest.mark.sumo
    def test_sumo_taxi_resumes_and_props_clear_in_place(self):
        with TemporaryDirectory() as folder:
            for kind in ("temporary_stop", "roadworks"):
                events = make_events(NET, 1, seed=3, kinds=(kind,), maintenance=True)
                routes = write_event_routes(events, Path(folder) / "events.rou.xml", end=60)
                fcd = Path(folder) / "positions.xml"
                subprocess.run(
                    [
                        SUMO,
                        "-n",
                        str(NET),
                        "-r",
                        str(routes),
                        "--step-length",
                        "0.5",
                        "--no-step-log",
                        "true",
                        "--end",
                        "180",
                        "--fcd-output",
                        str(fcd),
                    ],
                    check=True,
                    capture_output=True,
                    text=True,
                )
                tracks = defaultdict(list)
                for tick in ET.parse(fcd).getroot():
                    for car in tick.findall("vehicle"):
                        tracks[car.get("id")].append((float(tick.get("time")), float(car.get("speed"))))
                self.assertTrue(tracks)
                if kind == "temporary_stop":
                    speeds = [v for _, v in tracks["event0_temporary_stop"]]
                    self.assertGreater(speeds[0], 0)
                    self.assertGreater(max(speeds[speeds.index(0) :]), 2)
                else:
                    self.assertEqual(len(tracks), len(events[0]["items"]))
                    for track in tracks.values():
                        self.assertEqual(max(v for _, v in track), 0)
                        self.assertAlmostEqual(track[-1][0], 60, delta=1)
