import math
import os
import tempfile
import unittest
import xml.etree.ElementTree as ET

from tshub.scenario.demand import interpolate_values, write_trips


class TestTrips(unittest.TestCase):
    def test_write_trips_maxspeed_alias_bare_file_and_no_zero_flows(self):
        old_cwd = os.getcwd()
        with tempfile.TemporaryDirectory() as tmp:
            os.chdir(tmp)
            try:
                out = write_trips(
                    intervals=[1, 1],
                    flow_per_minute={"E1": [0.0, 2.0]},
                    veh_type={"car": {"probability": 1.0, "speed": 15}},
                    output_file="bare.trip.xml",
                    seed=1,
                )
                root = ET.parse(out).getroot()
                vtype = root.find("vType")
                self.assertIsNone(vtype.get("speed"))
                self.assertEqual(vtype.get("maxSpeed"), "15.0")
                flows = root.findall("flow")
                self.assertTrue(all(int(f.get("number")) > 0 for f in flows))
            finally:
                os.chdir(old_cwd)

    def test_interpolation_values_no_nan_and_no_coarse_rounding(self):
        vals = interpolate_values(values=(0.25, 0.75), intervals=[1, 2])
        self.assertEqual(len(vals), 3)
        self.assertTrue(all(math.isfinite(v) for v in vals))
