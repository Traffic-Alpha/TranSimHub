import tempfile
import unittest
from pathlib import Path

from tshub.data.analysis.outputs import Fcd, Routes, TLSProgram


class TestOutputs(unittest.TestCase):
    def test_analysis_empty_outputs_and_partial_cycle(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            empty_fcd = tmp / "empty_fcd.xml"
            empty_fcd.write_text("<fcd-export/>", encoding="utf-8")
            self.assertTrue(Fcd(empty_fcd).trajectory("v0").empty)

            partial_tls = tmp / "tls.xml"
            partial_tls.write_text(
                '<additional><tlLogic id="J0" programID="0">'
                '<phase duration="10" state="GGrr"/>'
                '<phase duration="3" state="yyrr"/>'
                "</tlLogic></additional>",
                encoding="utf-8",
            )
            cycles = TLSProgram(partial_tls).cycles("J0")
            self.assertEqual(len(cycles), 2)
            self.assertTrue((~cycles["complete"]).all())

            flow_rou = tmp / "flows.rou.xml"
            flow_rou.write_text(
                '<routes><flow id="f0" begin="0" end="60" number="5"/></routes>', encoding="utf-8"
            )
            self.assertTrue(Routes(flow_rou).departures().empty)
