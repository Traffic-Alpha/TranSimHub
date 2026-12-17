import pytest

from tshub import Release, Spawn, VehicleConfig
from tshub.sim.vehicle import Waypoints


@pytest.mark.parametrize(
    ("mode", "commands"),
    [
        ("lane", [{"lane_change": i} for i in (0, 1, 2, 3)]),
        ("speed", [{"speed_action": i} for i in (0, 1, 2)]),
        ("lane_continuous_speed", [{"lane_change": i, "target_speed": 5} for i in (0, 1, 2, -1)]),
    ],
)
def test_control_plan_and_release(task, mode, commands):
    spawn = {"car": Spawn(["29257863#2", "29257863#5"], depart_speed="5")}
    with task(vehicle=VehicleConfig(spawn=spawn, action_type=mode, tracker="ideal")) as driving:
        driving.reset(seed=13)
        state, info = driving.step()
        assert info["ready"]["vehicle"] == ["car"]
        with pytest.raises(ValueError):
            driving.step({"vehicle": {"car": {"typo": 0}}})
        for command in commands:
            state, info = driving.step({"vehicle": {"car": command}})
            assert not info["rejected"]["vehicle"]
        state, _ = driving.step({"vehicle": {"car": Waypoints([(5, 0), (10, 0)], dt=1, frame="body")}})
        assert state["vehicle"]["car"]["plan_progress"]
        _, info = driving.step({"vehicle": {"car": Release()}})
        assert not info["ready"]["vehicle"]
        _, info = driving.step({"vehicle": {"car": commands[0]}})
        assert info["rejected"]["vehicle"] == ["car"]
