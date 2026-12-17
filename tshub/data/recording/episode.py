"""Read interaction streams recorded by TranSimHub."""

import json
from itertools import pairwise
from pathlib import Path

from tshub.data.recording.reader import read_steps


class EpisodeReader:
    """Read an episode and stream adjacent pairs for decision analysis."""

    def __init__(self, directory):
        self.directory = Path(directory).resolve()
        self.metadata = json.loads((self.directory / "manifest.json").read_text(encoding="utf-8"))
        if self.metadata["schema"] != "tshub.episode.v1":
            raise ValueError("Unsupported episode schema")

    def steps(self):
        """Iterate states and the commands that led to them, including tick zero."""

        if "steps" not in self.metadata:
            raise ValueError("No interaction stream in this episode")
        return read_steps(self.directory / self.metadata["steps"])

    def transitions(self):
        """Stream consecutive (before, after) records, with submitted actions on after."""

        return pairwise(self.steps())
