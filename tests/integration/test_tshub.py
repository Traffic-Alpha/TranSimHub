"""One scenario, human demonstrations and external closed-loop decisions."""

import pytest
import yaml

from tests import JUNCTION
from tshub import AircraftConfig, Recorder, Scenario, TSHub
from tshub.data import EpisodeReader
from tshub.sim.aircraft import Forward

SIGNAL = "htddj_gsndj"


@pytest.mark.sumo
@pytest.mark.parametrize("internal", [False, True])
def test_static_network_live_limits(internal, tmp_path):
    path = tmp_path / "monitor.tshub.yaml"
    path.write_text(
        yaml.safe_dump(
            dict(
                version="3.0",
                name="monitor",
                ground=dict(config=str(JUNCTION.config), network=dict(with_internal=internal)),
            )
        )
    )
    scenario = Scenario.load(path)
    lane = "29257863#2_1"
    original = scenario.network.lanes[lane].max_speed
    with TSHub(scenario, lane=True, edge=True, end_time=1, step_length=1) as monitoring:
        obs, info = monitoring.reset(seed=42)
        assert obs["lane"].keys() == scenario.network.lanes.keys()
        assert obs["edge"].keys() == scenario.network.edges.keys()
        assert monitoring.network is scenario.network
        assert not info["done"] and not info["ready"]
        monitoring.sumo.lane.setMaxSpeed(lane, 41)
        result, info = monitoring.step()
        assert result["lane"][lane]["max_speed"] == 41
        assert result["edge"]["29257863#2"]["max_speed"] == 41
        assert original == scenario.network.lanes[lane].max_speed == obs["lane"][lane]["max_speed"]
        assert info["done"]
        with pytest.raises(RuntimeError):
            monitoring.step()


@pytest.mark.sumo
def test_human_recording_and_closed_loop(tmp_path):
    recorder = Recorder(tmp_path, metadata={"source": "human"})
    options = dict(
        traffic_light=True,
        vehicle=True,
        step_length=1,
        end_time=7,
        aircraft={"observer": AircraftConfig(position=(10, 20, 30), dynamics="kinematic")},
    )
    command = {"traffic_light": {SIGNAL: 0}, "aircraft": {"observer": Forward(1)}}
    with TSHub(JUNCTION, recorder=recorder, **options) as signal_control:
        obs, info = signal_control.reset(seed=23)
        assert info["ready"]["traffic_light"] == [SIGNAL]
        with pytest.raises(KeyError):
            signal_control.step({**command, "disabled": {}})
        with pytest.raises(KeyError):
            signal_control.step({**command, "aircraft": {"unknown": Forward(1)}})
        assert signal_control.clock.steps == 0
        _, info = signal_control.step(command)
        assert not info["rejected"]["traffic_light"]
        _, info = signal_control.step({"traffic_light": {SIGNAL: 1}})
        assert info["rejected"]["traffic_light"] == [SIGNAL]
        _, info = signal_control.step_until_ready(module="traffic_light", ids=[SIGNAL])
        assert info["time"] == 5
        _, info = signal_control.step_until_ready({"traffic_light": {SIGNAL: 1}}, module="traffic_light")
        assert info["done"]
        first = recorder.directory
        second, _ = signal_control.reset(seed=23)
        assert second == obs
    episode = EpisodeReader(first)
    assert episode.metadata["metadata"] == {"source": "human"}
    steps = list(episode.steps())
    assert len(steps) == 8 and steps[0]["actions"] is None
    assert steps[1]["input_tick"] == 0 and steps[1]["accepted"]["traffic_light"] == {SIGNAL: 0}
    assert steps[1]["actions"]["aircraft"]["observer"]["__type__"] == "Forward"
    assert steps[2]["actions"]["traffic_light"][SIGNAL] == 1 and steps[2]["accepted"] == {}
    assert len(list(EpisodeReader(recorder.directory).steps())) == 1

    # A task can translate policy output to commands without any training dependency.
    def policy(state):
        return {"traffic_light": {SIGNAL: int(state["traffic_light"][SIGNAL]["this_phase_index"] == 0)}}

    with TSHub(JUNCTION, **options) as validation:
        state, info = validation.reset(seed=23)
        assert state == obs
        state, info = validation.step_until_ready(policy(state), module="traffic_light")
        assert info["done"] and state["traffic_light"][SIGNAL]["this_phase_index"] == 1


def test_entry_validation():
    with pytest.raises(TypeError):
        TSHub()
    with pytest.raises(ValueError):
        TSHub(JUNCTION, lane={"with_internal": True})
    with pytest.raises(TypeError):
        TSHub(JUNCTION, vehicle="yes")
    with pytest.raises(TypeError):
        TSHub(JUNCTION, unknown_option=True)
    with TSHub(JUNCTION.source) as signal_control:
        for call in (signal_control.step, signal_control.step_until_ready):
            with pytest.raises(RuntimeError):
                call()
    signal_control.close()
