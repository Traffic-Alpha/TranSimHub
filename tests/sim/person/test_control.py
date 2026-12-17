import pytest

from tshub import PersonConfig, PersonSpawn, Release


def test_walk_speed_and_release(task):
    edges = ["gsndj_n7", "gsndj_s5"]
    with task(person=PersonConfig(spawn={"walker": PersonSpawn(edges)})) as crossing:
        crossing.reset(seed=1)
        _, info = crossing.step()
        assert "walker" in info["ready"]["person"]
        for invalid in ({"unknown": 1}, {"walk": []}, {"speed": float("nan")}, 1):
            with pytest.raises((KeyError, TypeError, ValueError)):
                crossing.step({"person": {"walker": invalid}})
        obs, _ = crossing.step({"person": {"walker": {"speed": 1.2, "ignore_red": True, "walk": edges}}})
        assert obs["person"]["walker"]["speed_override"] == 1.2
        obs, info = crossing.step({"person": {"walker": Release()}})
        assert "walker" not in info["ready"]["person"]
        assert obs["person"]["walker"]["speed_override"] is None
        _, info = crossing.step({"person": {"walker": {"speed": 1}}})
        assert info["rejected"]["person"] == ["walker"]
