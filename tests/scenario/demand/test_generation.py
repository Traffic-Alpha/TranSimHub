"""tshub.scenario: demand (trip / turndef / routes / events), additionals (detectors / meandata / tls), net_info."""

import os
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from tests import JUNCTION
from tshub import TSHub
from tshub.scenario.demand import (
    build_od_routes,
    build_routes,
    expand_series,
    interpolate_values,
    make_events,
    read_lengths,
    write_event_routes,
    write_person_trips,
    write_trips,
    write_turndef,
)
from tshub.scenario.detectors import (
    write_detectors,
    write_empty_additional,
    write_meandata,
    write_tls_outputs,
)
from tshub.scenario.network import get_edge_connections, get_tls_connections, get_tls_ids
from tshub.sim.traffic_light.queries import live_tls_connections

SINGLE_NET = JUNCTION.root / "network/single_junction.net.xml"
VTYPES = {"a": {"probability": 0.3}, "b": {"probability": 0.7}}


def flows(path):
    return ET.parse(path).getroot().findall("flow")


class TestDemandTripsAndInterpolation(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def write(self, flow, seed=1, name="t.xml"):
        path = os.path.join(self.tmp.name, name)
        return write_trips([1] * 60, flow, VTYPES, path, seed=seed)

    def test_low_flow_is_kept(self):
        path = self.write({"E1": [0.4] * 60})
        self.assertEqual(sum(int(f.get("number")) for f in flows(path)), 24)

    def test_od_and_sorted(self):
        path = self.write({("E1", "E5"): [2] * 60, "E2": [1] * 60})
        items = flows(path)
        self.assertEqual({f.get("to") for f in items}, {"E5", None})
        begins = [float(f.get("begin")) for f in items]
        self.assertEqual(begins, sorted(begins))

    def test_seed_reproducibility(self):
        flow = {"E1": [3] * 60}
        same = [
            self.write(flow, seed=s, name=f"{i}.xml").read_text(encoding="utf-8")
            for i, s in enumerate((1, 1, 2))
        ]
        self.assertEqual(same[0], same[1])
        self.assertNotEqual(same[0], same[2])

    def test_person_trips_edges_and_integer_numbers(self):
        trip = Path(self.tmp.name) / "p.trip.xml"
        write_person_trips([1] * 10, {("top_1", "E1__bottom_2"): [0.5] * 10}, output_file=trip)
        items = ET.parse(trip).getroot().findall("personFlow")
        self.assertEqual(sum(int(p.get("number")) for p in items), 5)
        walk = items[0].find("walk")
        self.assertEqual((walk.get("from"), walk.get("to")), ("top_1", "E1__bottom_2"))

    def test_expand_series_does_not_mutate_input(self):
        values = {"E1": [1.0, 2.0]}
        _, first = expand_series(values, [2, 3], smooth=False)
        _, second = expand_series(values, [2, 3], smooth=False)
        self.assertEqual(values, {"E1": [1.0, 2.0]})
        self.assertEqual(first, second)
        self.assertEqual(len(first["E1"]), 5)
        smooth = interpolate_values([1.0, 2.0], [1, 2])
        self.assertEqual(len(smooth), 3)


class TestDemandBuildersEndToEnd(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.out = Path(self.tmp.name)

    def test_write_turndef_single_step_and_probabilities(self):
        path = write_turndef(
            SINGLE_NET,
            intervals=[2, 3],
            turn_ratios={("gsndj_s4", "161701303#10"): [0.2, 0.4]},
            output_file=self.out / "turns.xml",
        )
        root = ET.parse(path).getroot()
        intervals = root.findall("interval")
        self.assertEqual(len(intervals), 2)
        for iv in intervals:
            probs = [
                float(r.get("probability")) for r in iv.findall("edgeRelation") if r.get("from") == "gsndj_s4"
            ]
            self.assertAlmostEqual(sum(probs), 1.0, places=6)

    @pytest.mark.sumo
    def test_build_routes_and_od_routes_with_sumo_routers(self):
        res_turn = build_routes(
            net_file=SINGLE_NET,
            intervals=[2],
            edge_flow_per_minute={"gsndj_s4": [5.0], "gsndj_n7": [5.0]},
            turn_ratios={("gsndj_s4", "161701303#10"): [0.3]},
            veh_type={"car": {"probability": 1.0, "maxSpeed": 15}},
            output_route=self.out / "turn.rou.xml",
            seed=7,
        )
        self.assertTrue(res_turn.route.is_file())
        self.assertGreater(len(ET.parse(res_turn.route).getroot().findall("vehicle")), 0)

        res_od = build_od_routes(
            net_file=SINGLE_NET,
            intervals=[2],
            od_flow_per_minute={("gsndj_s4", "gsndj_s5"): [4.0]},
            veh_type={"car": {"probability": 1.0, "maxSpeed": 15}},
            output_route=self.out / "od.rou.xml",
            seed=7,
        )
        self.assertTrue(res_od.route.is_file())
        self.assertGreater(len(ET.parse(res_od.route).getroot().findall("vehicle")), 0)

    def test_events_write_route(self):
        lengths = read_lengths()
        events = make_events(SINGLE_NET, count=2, seed=1, kinds=("accident", "roadworks"), lengths=lengths)
        out_path = write_event_routes(events, self.out / "events.rou.xml", lengths=lengths)
        self.assertTrue(out_path.is_file())
        self.assertEqual(ET.parse(out_path).getroot().tag, "routes")


class TestAdditionalsAndNetInfo(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.out = Path(self.tmp.name)

    def test_net_info_queries(self):
        tls_ids = get_tls_ids(SINGLE_NET)
        self.assertEqual(tls_ids, ["htddj_gsndj"])
        conns = get_edge_connections(SINGLE_NET, "gsndj_s4")
        self.assertIn("Out", conns)
        self.assertTrue(conns["Out"])

    @pytest.mark.sumo
    def test_static_detectors_match_traci_detectors(self):
        static_dir = self.out / "static"
        traci_dir = self.out / "traci"
        static_files = write_detectors(
            SINGLE_NET,
            static_dir,
            detectors={"e1": {}, "e1_internal": {}, "e2": {"detector_length": 50}, "e3": {}},
        )

        with TSHub(JUNCTION, end_time=10) as env:
            env.reset(seed=1)
            traci_files = write_detectors(
                env.sumo,
                traci_dir,
                detectors={"e1": {}, "e1_internal": {}, "e2": {"detector_length": 50}, "e3": {}},
            )
            static_conns = get_tls_connections(SINGLE_NET)

            traci_conns = live_tls_connections(env.sumo)
            self.assertEqual(static_conns, traci_conns)

        for name in ("e1", "e1_internal", "e2", "e3"):
            self.assertEqual(
                static_files[name].read_text(encoding="utf-8"),
                traci_files[name].read_text(encoding="utf-8"),
                name,
            )

    def test_meandata_tls_outputs_and_empty_additional(self):
        md = write_meandata(
            self.out / "md.add.xml", edge_data_file="e.out.xml", lane_data_file="l.out.xml", period=60
        )
        self.assertEqual(len(ET.parse(md).getroot()), 2)

        tls_add = write_tls_outputs(SINGLE_NET, self.out / "tls.add.xml")
        self.assertEqual(len(ET.parse(tls_add).getroot().findall("timedEvent")), 4)

        empty = write_empty_additional(self.out / "empty.add.xml")
        self.assertEqual(ET.parse(empty).getroot().tag, "additional")


if __name__ == "__main__":
    unittest.main()


def test_origin_destination_pairs_are_unambiguous(tmp_path):
    path = tmp_path / "walk.xml"
    write_person_trips([1], {("a__b", "c"): [1], ("a", "b__c"): [1]}, path)
    rows = ET.parse(path).findall("personFlow")
    assert len({row.get("id") for row in rows}) == 2
    assert {(row.find("walk").get("from"), row.find("walk").get("to")) for row in rows} == {
        ("a__b", "c"),
        ("a", "b__c"),
    }
    with pytest.raises(ValueError):
        write_person_trips([1], {"a__b": [1]}, path)
