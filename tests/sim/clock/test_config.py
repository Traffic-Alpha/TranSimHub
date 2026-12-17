import unittest

import pytest

from tests import JUNCTION
from tshub import (
    AircraftConfig,
    PersonConfig,
    PersonSpawn,
    SimClock,
    Spawn,
    SumoConfig,
    SumoOutputs,
    TrafficLightConfig,
    TSHub,
    V2XConfig,
    VehicleConfig,
)


class TestConfig(unittest.TestCase):
    def test_clock_and_config_validations(self):
        clock = SimClock(step_ms=100)
        with self.assertRaises(ValueError):
            clock.every(0.0)
        with self.assertRaises(ValueError):
            clock.every(-1.0)

        with self.assertRaises(TypeError):
            SumoOutputs(additional_files="det.add.xml")
        outs = SumoOutputs(additional_files=["/work/exp.add/det.add.xml", "/work/plain.xml"])
        self.assertEqual(outs.rotated_files(), ["/work/exp.add/det.out.xml"])

        with self.assertRaises(ValueError):
            SumoConfig(libsumo=True, gui=True)
        with self.assertRaises(ValueError):
            SumoConfig(libsumo=True, num_clients=2)
        with self.assertRaises(TypeError):
            Spawn(route="E0")
        with self.assertRaises(TypeError):
            PersonSpawn(edges="E0")
        with self.assertRaises(ValueError):
            AircraftConfig(position=(0.0, 0.0))
        with self.assertRaises(ValueError):
            V2XConfig(vehicles="unknown_selector")

        cmd_default = TSHub(JUNCTION).process.build_cmd(42)
        self.assertNotIn("-b", cmd_default)
        cmd_zero = TSHub(JUNCTION, begin_time=0).process.build_cmd(42)
        self.assertIn("-b", cmd_zero)
        self.assertEqual(cmd_zero[cmd_zero.index("-b") + 1], "0")


def test_continuous_lane_changes_can_be_overridden():
    option = "--lanechange.duration"
    for config, expected in [(SumoConfig(), 3.0), (SumoConfig(lanechange_duration=0), 0.0)]:
        cmd = TSHub(JUNCTION, sumo=config).process.build_cmd(42)
        assert float(cmd[cmd.index(option) + 1]) == expected
        assert cmd.count(option) == 1
    inherited = TSHub(JUNCTION, sumo=SumoConfig(lanechange_duration=None))
    assert option not in inherited.process.build_cmd(42)


def test_invalid_configs_are_rejected_before_launch():
    for invalid in (
        dict(begin_time=-1),
        dict(begin_time=10, end_time=10),
        dict(step_length=0.0001),
        dict(seed=-1),
        dict(num_clients=0),
        dict(end_time=0),
        dict(end_time=float("nan")),
        dict(collision_action="invalid"),
        dict(extra_args="text"),
        dict(libsumo=True, remote_port=123),
    ):
        with pytest.raises((TypeError, ValueError)):
            if invalid.keys() & {"begin_time", "end_time", "step_length", "seed"}:
                TSHub(JUNCTION, **invalid)
            else:
                SumoConfig(**invalid)

    for create in (
        lambda: VehicleConfig(reference_path_spacing=0),
        lambda: VehicleConfig(controlled_ids="a"),
        lambda: PersonConfig(controlled_types="a"),
        lambda: Spawn([]),
        lambda: PersonSpawn([]),
        lambda: TrafficLightConfig(ids=[]),
        lambda: AircraftConfig((1, 2, 3), color=(0,)),
        lambda: AircraftConfig((1, 2, 3), camera_fov_deg=180),
        lambda: AircraftConfig((1, 2, float("inf"))),
    ):
        with pytest.raises((TypeError, ValueError)):
            create()
    for key, value in [
        ("vehicles", 3),
        ("rsu", []),
        ("rsu", "unknown"),
        ("carrier_ghz", 0),
        ("bandwidth_hz", 0),
        ("broadcast_rate_bps", 0),
        ("max_range", -1),
        ("max_spectral_efficiency", 0),
    ]:
        with pytest.raises((TypeError, ValueError)):
            V2XConfig(**{key: value})
    with pytest.raises(ValueError):
        V2XConfig(radio={"unknown": {}}).radios()
    assert V2XConfig(radio={"rsu": {"tx_power_dbm": 12}}).radios()["rsu"].tx_power_dbm == 12
