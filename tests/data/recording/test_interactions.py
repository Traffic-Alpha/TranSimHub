import numpy as np
import pytest

from tshub import AircraftConfig, Recorder, V2XConfig
from tshub.data import EpisodeReader
from tshub.sim.aircraft import Compass
from tshub.sim.v2x import Message


def test_interactions_and_restart(task, tmp_path):
    recorder = Recorder(tmp_path)
    with task(
        recorder=recorder,
        traffic_light=True,
        vehicle=True,
        aircraft={"a": AircraftConfig((0, 0, 12))},
        v2x=V2XConfig(rsu={"b": (0, 0)}),
    ) as monitoring:
        monitoring.reset(seed=4)
        command = {
            "v2x": {"a": [Message("a", "b", {"bytes": b"rgb", "array": np.array([1, 2]), "id": np.int32(2)})]}
        }
        _, info = monitoring.step(command)
        assert info["step"] == 1
        with pytest.raises(ValueError):
            monitoring.reset(seed=-1)
        monitoring.step()

    first = EpisodeReader(recorder.directory)
    _, sent, result = first.steps()
    assert sent["actions"]["v2x"]["a"][0]["payload"] == {"bytes": b"rgb", "array": [1, 2], "id": 2}
    assert result["input_tick"] == sent["tick"]
    another = Recorder(tmp_path)
    with task(recorder=another) as monitoring:
        monitoring.reset(seed=2)
    assert another.directory != first.directory and len(list(first.steps())) == 3


def test_reject_invalid_batches_before_time_advances(task):
    with task(traffic_light=True, lane=True, v2x=True) as control:
        _, initial = control.reset(seed=1)
        assert "htddj_gsndj" in initial["ready"]["v2x"]
        for command in (
            1,
            {"traffic_light": [1]},
            {"traffic_light": {"htddj_gsndj": 2}},
            {"lane": {"any": 3}},
            {"v2x": {"unknown": 1}},
        ):
            with pytest.raises((ValueError, TypeError, KeyError)):
                control.step(command)
            assert control.clock.steps == 0
        _, info = control.step({"traffic_light": None})
        assert info["step"] == 1


def test_corrupt_input_tick_is_not_paired(task, tmp_path):
    recorder = Recorder(tmp_path)
    with task(recorder=recorder) as control:
        control.reset(seed=42)
        control.step()
    episode = EpisodeReader(recorder.directory)
    assert episode.metadata["step_count"] == 1
    before, after = next(episode.transitions())
    assert before["tick"] == after["input_tick"]
    path = recorder.directory / "steps.jsonl"
    path.write_text(path.read_text().replace('"input_tick": 0', '"input_tick": 9'))
    with pytest.raises(ValueError, match="timestamp"):
        list(episode.transitions())


def test_actions_have_one_training_representation(task, tmp_path):
    recorder = Recorder(tmp_path)
    with task(
        recorder=recorder,
        aircraft={"a": AircraftConfig((0, 0, 20), action_type="horizontal_movement")},
        v2x=True,
    ) as control:
        control.reset(seed=42)
        command = Compass(5, 2)
        packet = Message("a", "broadcast", {"speed": 5})
        for invalid in ((5, 2), [5, 2]):
            with pytest.raises(TypeError):
                control.step({"aircraft": {"a": invalid}})
        initial_task = control.modules["aircraft"].aircraft["a"].task
        for invalid in (packet, (packet,), []):
            with pytest.raises(TypeError):
                control.step({"aircraft": {"a": command}, "v2x": {"a": invalid}})
        assert control.clock.steps == 0
        assert control.modules["aircraft"].aircraft["a"].task is initial_task
        control.step({"aircraft": {"a": command}, "v2x": {"a": [packet]}})
    (transition,) = EpisodeReader(recorder.directory).transitions()
    before, after = transition
    assert after["input_tick"] == before["tick"] == 0
    assert after["accepted"] == after["actions"]
    assert after["accepted"]["aircraft"]["a"] == {"__type__": "Compass", "speed": 5, "index": 2}
    assert after["accepted"]["v2x"]["a"][0]["payload"] == {"speed": 5}
