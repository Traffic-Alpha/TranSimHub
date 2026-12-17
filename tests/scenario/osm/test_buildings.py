import tempfile
import unittest
from pathlib import Path

from tshub.scenario.osm.poly_tags import prepare_osm_for_polyconvert
from tshub.scenario.osm.typemaps import merge_typemaps


class TestBuildings(unittest.TestCase):
    def test_osm_building_part_no_and_typemaps_empty(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            osm = tmp / "m.osm"
            out = tmp / "out.osm"
            osm.write_text(
                '<osm><way id="1"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="1"/>'
                '<tag k="building:part" v="no"/></way></osm>',
                encoding="utf-8",
            )
            self.assertEqual(prepare_osm_for_polyconvert(osm, out), 0)
            with self.assertRaises(ValueError):
                merge_typemaps([], tmp / "merged.xml")
