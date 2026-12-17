"""Shared sample locations for the test suite."""

from pathlib import Path

from tshub import Scenario

ROOT = Path(__file__).resolve().parents[1]
JUNCTION = Scenario.load(ROOT / "examples/sample_scenes/single_junction/scene.tshub.yaml")
