from dataclasses import replace
from pathlib import Path

import pytest

from tests import JUNCTION, ROOT
from tshub import Scenario, SumoConfig, TSHub

SAMPLES = ROOT / "examples/sample_scenes"


@pytest.mark.parametrize("name", ["single_junction", "osm_berlin"])
def test_sample_manifest(name, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    scene = Scenario.load(SAMPLES / name / "scene.tshub.yaml")
    assert scene.name == name
    assert scene.network.lanes
    with TSHub(scene.source, sumo=SumoConfig(libsumo=True)) as task:
        assert task.scenario == scene
        assert task.process.scene.config == scene.config
        task.reset(seed=42)
        task.step()


@pytest.mark.parametrize("source", [JUNCTION.root, JUNCTION.config, "single_junction", "scene.json"])
def test_no_file_discovery(source):
    with pytest.raises(ValueError, match="tshub.yaml"):
        Scenario.load(source)


@pytest.mark.parametrize("entry_name", ["tshub.yaml", "city.tshub.yaml"])
def test_explicit_traffic_plan_and_optional_resources(tmp_path, entry_name):
    cfg = tmp_path / "ground"
    cfg.mkdir()
    for plan in ("peak", "quiet"):
        (cfg / f"{plan}.sumocfg").write_text(
            f'<configuration><input><net-file value="{plan}.net.xml"/></input></configuration>'
        )
        (cfg / f"{plan}.net.xml").touch()
    entry = tmp_path / entry_name
    entry.write_text("version: '3.0'\nname: city\nground:\n  config: ground/quiet.sumocfg\nevents: null\n")
    scene = Scenario.load(entry)
    assert not scene.events
    assert scene.net_file == cfg / "quiet.net.xml"
    peak_entry = tmp_path / "peak.tshub.yaml"
    peak_entry.write_text(entry.read_text().replace("quiet.sumocfg", "peak.sumocfg"))
    peak = Scenario.load(peak_entry)
    assert peak.net_file == cfg / "peak.net.xml"
    assert Scenario.load(entry).config == scene.config
    with pytest.raises(FileNotFoundError):
        (cfg / "peak.sumocfg").unlink()
        Scenario.load(peak_entry)


@pytest.mark.parametrize("field", ["ground: null", "ground: {}", "ground: {config: bad.xml}"])
def test_invalid_ground(tmp_path: Path, field):
    source = tmp_path / "bad.tshub.yaml"
    source.write_text(f"version: '3.0'\nname: city\n{field}\n")
    with pytest.raises(ValueError, match="ground.config|sumocfg"):
        Scenario.load(source)


@pytest.mark.parametrize(("name", "kind"), [("single_junction", "breakdown"), ("osm_berlin", "roadworks")])
def test_sample_event_pair(name, kind):
    folder = SAMPLES / name
    baseline = Scenario.load(folder / "scene.tshub.yaml")
    incident = Scenario.load(folder / "scene_with_events.tshub.yaml")
    assert not baseline.events
    assert incident.events[0]["type"] == kind
    assert incident.with_events([]) == replace(baseline, source=incident.source)
    assert bool(baseline.network.buildings) == (name == "osm_berlin")
    for scene in (baseline, incident):
        with TSHub(scene, sumo=SumoConfig(libsumo=True), end_time=15, step_length=0.1) as monitor:
            assert monitor.network is scene.network
            obs, info = monitor.reset(seed=42)
            while not info["done"]:
                obs, info = monitor.step()
            assert any(key.startswith("event0_") for key in obs["vehicle"]) == (scene is incident)
            if scene is incident:
                (record,) = monitor.event_insertion.records
                assert record["planned_s"] == 10 and not record["missing"]
