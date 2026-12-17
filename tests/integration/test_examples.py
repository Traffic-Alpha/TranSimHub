"""Check the handoff between the human demonstration and offline dataset examples."""

import pytest

from examples.data.recording.read_transitions import signal_samples
from examples.data.recording.signal_demonstration import JUNCTION, collect
from tests import JUNCTION as JUNCTION_SCENE
from tshub.data import EpisodeReader


@pytest.mark.sumo
def test_signal_demonstration_exports_decisions_only(tmp_path, monkeypatch):
    choices = iter(["0", "1", "q"])
    monkeypatch.setattr("builtins.input", lambda prompt: next(choices))
    directory = collect(JUNCTION_SCENE, tmp_path, seconds=15)

    episode = EpisodeReader(directory)
    steps = list(episode.steps())
    samples = list(signal_samples(episode))
    # Holding takes five seconds. Switching adds three seconds of yellow to the next interval.
    assert steps[-1]["time_s"] == 13
    assert [(row["tick"], row["action"]) for row in samples] == [(0, 0), (5, 1)]
    signal = steps[5]["state"]["traffic_light"][JUNCTION]
    assert samples[1]["occupancy_by_movement"] == dict(
        zip(signal["movement_ids"], signal["last_step_occupancy"])
    )
    assert samples[1]["lights"] == steps[5]["state"]["traffic_light"][JUNCTION]["signal_state"]
    assert samples[1]["next_lights"] == steps[6]["state"]["traffic_light"][JUNCTION]["signal_state"]
