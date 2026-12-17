import subprocess
import sys

from tests import JUNCTION
from tshub import __version__


def test_public_import_and_scenario():
    assert __version__ == "3.0.0"
    subprocess.run(
        [
            sys.executable,
            "-c",
            """
import sys
from tshub import TSHub, Scenario, Recorder
assert Scenario.load(sys.argv[1]).network.lanes
assert {"torch", "gym", "gymnasium", "matplotlib.pyplot"}.isdisjoint(sys.modules)
""",
            str(JUNCTION.source),
        ],
        check=True,
    )
