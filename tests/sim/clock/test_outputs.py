from tests import JUNCTION
from tshub import SumoConfig, SumoOutputs, TSHub


def test_output_options_and_rotation(tmp_path):
    summary = tmp_path / "run" / "summary.xml"
    outputs = SumoOutputs(
        summary=str(summary), tripinfo=str(tmp_path / "trips.xml"), fcd=str(tmp_path / "trace.xml")
    )
    with TSHub(JUNCTION, sumo=SumoConfig(libsumo=True, outputs=outputs)) as monitoring:
        monitoring.reset(seed=1)
        monitoring.step()
        monitoring.reset(seed=2)
        assert summary.with_name("summary_1.xml").is_file()
        monitoring.step()
    assert summary.is_file()


def test_statistics_preserve_detectors(tmp_path):
    extra = tmp_path / "extra.add.xml"
    extra.write_text("<additional/>")
    config = SumoConfig(
        libsumo=True, collision_action="warn", outputs=SumoOutputs(additional_files=[str(extra), str(extra)])
    )
    with TSHub(JUNCTION, sumo=SumoConfig(libsumo=True)) as baseline:
        baseline.reset(seed=42)
        expected = baseline.sumo.inductionloop.getIDList(), baseline.sumo.lanearea.getIDList()
        assert all(expected)
    with TSHub(JUNCTION, sumo=config) as task:
        cmd = task.process.build_cmd(42)
        assert cmd[cmd.index("--collision.action") + 1] == "warn"
        assert cmd[cmd.index("-a") + 1].split(",") == [*map(str, JUNCTION.additional_files), str(extra)]
        for seed in (1, 2):
            task.reset(seed=seed)
            assert (task.sumo.inductionloop.getIDList(), task.sumo.lanearea.getIDList()) == expected
