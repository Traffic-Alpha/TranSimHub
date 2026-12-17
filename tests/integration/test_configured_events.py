"""Configured SUMO insertion, traffic schedules and runtime checks."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock
from xml.etree import ElementTree as ET

from tshub.scenario.events.config import configured_routes, load_events
from tshub.sim.events.insertion import EventInsertion

SCENE = Path(__file__).resolve().parents[1] / "fixtures/barcelona"
NET = SCENE / "network/split.net.xml"


class ConfiguredEventTests(TestCase):
    def test_full_schedule(self):
        with TemporaryDirectory() as folder:
            route = Path(folder) / "schedule.xml"
            events = configured_routes(NET, load_events(SCENE / "events.example.json"), route)
            doc = ET.parse(route)
            scheduled = [e for e in doc.getroot() if e.tag in ("vehicle", "person")]
            departures = [float(e.get("depart")) for e in scheduled]
            self.assertEqual(departures, sorted(departures))
            self.assertEqual(len({e.get("id") for e in scheduled}), len(scheduled))
            self.assertEqual(len(set(e["kind"] for e in events)), 7)
            self.assertTrue(all(e.get("insertionChecks") is None for e in scheduled))
            self.assertEqual(
                [e.get("type") for e in scheduled if e.get("id").startswith("event0_")],
                ["crash_sedan_rear", "crash_hatchback"],
            )

    def test_modes_and_guardrails(self):
        row = dict(type="accident", lane="arago_1_in_2", begin=7, position=150, duration=20)
        with TemporaryDirectory() as folder:
            route = Path(folder) / "test.xml"
            for response, n in (("none", 2), ("police", 3), ("medical", 4), ("full", 5)):
                configured_routes(NET, [dict(row, response=response)], route)
                self.assertEqual(len(ET.parse(route).findall("vehicle")), n)
            for change in (
                dict(type="inspection"),
                dict(mode="unknown"),
                dict(position=3),
                dict(duration=0),
                dict(mode="rear_accelerate", rear_target_speed=5),
                dict(type="major_accident", lane="arago_1_in_5"),
                dict(position=float("nan")),
                dict(response="full", duration=5),
            ):
                with self.assertRaises(ValueError):
                    configured_routes(NET, [dict(row, **change)], route)


class RuntimeInsertionTests(TestCase):
    def test_blocked_slot_cleared_at_departure_only(self):
        with TemporaryDirectory() as folder:
            route = Path(folder) / "test.xml"
            log = Path(folder) / "report.json"
            row = dict(type="accident", lane="arago_1_in_2", position=158, begin=6, duration=13)
            configured_routes(NET, [row], route)
            plan = EventInsertion(route, log)
            ids = [v.get("id") for v in ET.parse(route).iterfind("vehicle")]
            api = Mock()
            api.lane.getLastStepVehicleIDs.return_value = ("before", "inside", "after")
            api.vehicle.getLanePosition.side_effect = {
                "before": 38,
                "inside": 143,
                "after": 182,
                ids[0]: 115,
                ids[1]: 107,
                "merge": 138,
            }.__getitem__
            api.vehicle.getLength.return_value = 4
            api.vehicle.getSpeed.return_value = 8
            api.vehicle.getMinGap.return_value = 2.5
            api.vehicle.getDecel.return_value = 4.5
            api.simulation.getDepartedIDList.return_value = ids
            api.simulation.getDepartedPersonIDList.return_value = ()
            clock = SimpleNamespace(now_ms=5900, time_s=5.9, step_s=0.1)
            plan.before_step(api, clock)
            api.vehicle.remove.assert_not_called()
            clock.now_ms = 6000
            clock.time_s = 6
            plan.before_step(api, clock)
            api.lane.getLastStepVehicleIDs.assert_called_once_with("arago_1_in_2")
            api.vehicle.unsubscribe.assert_called_once_with("inside")
            api.vehicle.remove.assert_called_once_with("inside")
            plan.after_step(api)
            api.vehicle.getIDList.return_value = [*ids, "merge"]
            api.vehicle.getLeader.side_effect = [("merge", 19), (ids[0], 3)]
            clock.now_ms = 6100
            clock.time_s = 6.1
            plan.before_step(api, clock)
            plan.after_step(api)
            item = json.loads(log.read_text())[0]
            self.assertEqual(item["inserted"], ids)
            self.assertEqual([x["id"] for x in item["removed"]], ["inside", "merge"])
            self.assertEqual(item["missing"], [])
