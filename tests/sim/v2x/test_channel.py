import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np

from tshub.sim.v2x.channels import A2GParams, ChannelModel, Node, default_radios, outage_probability
from tshub.sim.v2x.messages import Message, Periodic, image_size_bits, payload_size_bits, spat


class TestChannel(unittest.TestCase):
    def test_spat_at_phase_boundary_preserves_future_green_windows(self):
        phases = [
            SimpleNamespace(state="GGrr", duration=10.0),
            SimpleNamespace(state="yyrr", duration=3.0),
            SimpleNamespace(state="rrGG", duration=10.0),
            SimpleNamespace(state="rryy", duration=3.0),
        ]
        tls_api = MagicMock()
        tls_api.getProgram.return_value = "0"
        tls_api.getAllProgramLogics.return_value = [SimpleNamespace(programID="0", phases=phases)]
        tls_api.getRedYellowGreenState.return_value = "GGrr"
        tls_api.getNextSwitch.return_value = 10.0  # remaining == 0.0
        tls_api.getPhase.return_value = 0
        sumo = SimpleNamespace(trafficlight=tls_api)

        msg = spat(sumo, "J0", time=10.0, horizon=30.0)
        self.assertEqual(msg["time_to_switch"], 0.0)
        # Next green for links 2,3 starts after 3s yellow -> (3.0, 13.0)
        self.assertIn((3.0, 13.0), msg["green_windows"][2])
        self.assertIn((16.0, 26.0), msg["green_windows"][0])

    def test_v2x_validations_and_channel_stability(self):
        with self.assertRaises(ValueError):
            Periodic(src="rsu", payload=lambda *_: {}, interval=0.0, dst="broadcast")
        with self.assertRaises(ValueError):
            Message(src="v0", dst="v1", topic="test", payload={}, size_bits=-1)
        with self.assertRaises(ValueError):
            image_size_bits(640, 480, compression=0.0)

        arr = np.zeros((10, 10), dtype=np.uint8)
        bits = payload_size_bits({"img": arr, "flag": np.bool_(True)})
        # Raw array is 800 bits; json overhead should be tiny (not 4x tolist expansion)
        self.assertGreaterEqual(bits, 800)
        self.assertLess(bits, 1200)

        self.assertEqual(outage_probability(mean_snr_db=-5000.0, rate_bps=1e6, bandwidth_hz=1e6), 1.0)
        self.assertEqual(outage_probability(mean_snr_db=20.0, rate_bps=1e12, bandwidth_hz=1e3), 1.0)

        ch = ChannelModel(5.9, 10e6, default_radios(), A2GParams(), np.random.default_rng(42))
        a, b = Node("a", "vehicle", (0.0, 0.0, 1.5)), Node("b", "vehicle", (10.0, 0.0, 1.5))
        first = ch.shadow(a, b, time=0.0)
        state_before = ch.rng.bit_generator.state
        second = ch.shadow(a, b, time=1.0)
        self.assertEqual(first, second)
        self.assertEqual(ch.rng.bit_generator.state, state_before)
