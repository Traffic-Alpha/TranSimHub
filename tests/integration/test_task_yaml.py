"""End-to-end checks for a single task file."""

import json

import pytest
import yaml

from tests import JUNCTION, ROOT
from tshub import PersonSpawn, Scenario, Spawn, SumoConfig, TrafficLightConfig, TSHub
from tshub.data import EpisodeReader

EXAMPLES = ROOT / "examples"
INCIDENT = EXAMPLES / "sample_scenes/single_junction/scene_with_events.tshub.yaml"


def task_file(folder, **options):
    source = folder / "demo.tshub.yaml"
    data = dict(version="3.0", name="demo", ground={"config": str(JUNCTION.config)})
    source.write_text(yaml.safe_dump({**data, **options}))
    return source


def test_time_module_and_recording_settings(tmp_path, monkeypatch):
    source = task_file(
        tmp_path,
        simulation=dict(begin_time=1, step_length=0.5, end_time=2, seed=42),
        modules=dict(vehicle=True, traffic_light={"decision_interval": 6}, lane=True, edge=False, v2x=True),
        aircraft={"observer": dict(position=[10, 20, 30], dynamics="kinematic")},
        record=dict(output="runs", metadata={"source": "yaml"}),
    )
    monkeypatch.chdir(ROOT)
    with TSHub(source, sumo=SumoConfig(libsumo=True)) as task:
        assert task.tls_config.decision_interval == 6
        assert task.aircraft_configs["observer"].position == (10, 20, 30)
        obs, info = task.reset()
        assert info["seed"] == 42 and info["time"] == 1
        assert {"vehicle", "traffic_light", "lane", "aircraft", "v2x"} <= obs.keys()
        assert "edge" not in obs
        assert task.step()[1]["time"] == 1.5
        assert task.step()[1]["done"]
        folder = task.recorder.directory
    assert folder.parent == tmp_path / "runs"
    recording = EpisodeReader(folder)
    assert recording.metadata["metadata"] == {"source": "yaml"}
    assert len(list(recording.steps())) == 3


def test_python_overrides_are_local_and_keep_explicit_false(tmp_path):
    source = task_file(
        tmp_path,
        simulation=dict(step_length=1, end_time=120, seed=9),
        modules=dict(vehicle=True, lane=True, traffic_light=dict(decision_interval=5)),
        aircraft={"a": {"position": [1, 2, 3]}},
        record=dict(output="never"),
    )
    scene = Scenario.load(source)
    options = SumoConfig(libsumo=True)
    with TSHub(
        scene,
        sumo=options,
        end_time=10,
        step_length=0.25,
        vehicle=False,
        lane=False,
        traffic_light=TrafficLightConfig(decision_interval=8),
        aircraft={},
        recorder=False,
        seed=0,
    ) as task:
        assert task.recorder is None
        assert task.settings.step_length == 0.25 and task.settings.end_time == 10
        assert task.tls_config.decision_interval == 8
        obs, info = task.reset()
        assert info["seed"] == 0
        assert not {"vehicle", "lane", "aircraft"}.intersection(obs)
        assert task.reset(seed=17)[1]["seed"] == 17
    with TSHub(scene) as other:
        assert other.vehicle_config is not None and other.lane_enabled
        assert other.settings.end_time == 120 and other.tls_config.decision_interval == 5
    assert not (tmp_path / "never").exists()


def test_nested_spawn_and_internal_lanes(tmp_path):
    source = task_file(
        tmp_path,
        ground={"config": str(JUNCTION.config), "network": {"with_internal": True}},
        modules={
            "vehicle": {"spawn": {"car": {"route": ["edge"]}}},
            "person": {"spawn": {"walker": {"edges": ["edge"]}}},
            "lane": True,
            "edge": True,
        },
    )
    with TSHub(source) as task:
        assert isinstance(task.vehicle_config.spawn["car"], Spawn)
        assert isinstance(task.person_config.spawn["walker"], PersonSpawn)
        assert task.scenario.network_config.with_internal and task.edge_enabled


def test_events_repeated_episode_and_background_routes(tmp_path):
    schedule = [{"type": "breakdown", "lane": "gsndj_s4_2", "position": 120, "begin": 2, "duration": 20}]
    source = task_file(
        tmp_path,
        simulation={"step_length": 0.1, "end_time": 15},
        events=schedule,
        modules={"vehicle": True},
        record={"output": "runs"},
    )
    with TSHub(source, sumo=SumoConfig(libsumo=True)) as task:
        for _ in range(2):
            _, info = task.reset(seed=1)
            while not info["done"]:
                obs, info = task.step()
            folder = task.recorder.directory
            assert json.loads((folder / "events.json").read_text())["events"] == schedule
            records = json.loads((folder / "event_insertions.json").read_text())
            assert len(records) == 1 and records[0]["planned_s"] == 2
            assert records[0]["missing"] == []
            assert records[0]["inserted"][0] in obs["vehicle"]
            route = task.event_insertion.route
            cmd = task.process.build_cmd(1, route)
            assert cmd[cmd.index("-r") + 1].split(",") == [str(route), str(JUNCTION.routes[0])]
            assert any(not key.startswith("event") for key in obs["vehicle"])
    assert not route.exists() and not (tmp_path / "events.rou.xml").exists()


@pytest.mark.parametrize(
    ("settings", "field"),
    [
        ({"modules": {"vehicl": True}}, "modules.vehicl"),
        ({"modules": {"vehicle": {"spawn": "car"}}}, "modules.vehicle"),
        ({"simulation": {"step_length": 0}}, "simulation"),
        ({"record": {"metadata": {}}}, "record.output"),
        ({"aircraft": {"abc": {"position": [1, 2]}}}, "aircraft.abc"),
        ({"events": [{}]}, "events"),
        ({"events": "plan.json"}, "events"),
        ({"modules": {"network": True}}, "modules.network"),
        ({"scene": "other.tshub.yaml"}, "scene"),
    ],
)
def test_bad_settings_fail_with_field_name(tmp_path, settings, field):
    with pytest.raises(ValueError, match=field):
        TSHub(task_file(tmp_path, **settings))


def test_disable_or_replace_events():
    scene = Scenario.load(INCIDENT)
    with TSHub(scene, recorder=False, events=[]) as task:
        assert not task.scenario.events
    new_event = dict(scene.events[0], begin=18)
    with TSHub(scene, recorder=False, events=[new_event]) as task:
        assert task.scenario.events == [new_event]
    assert scene.events[0]["begin"] == 10
