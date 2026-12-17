import math

import pytest

from tshub import AircraftConfig
from tshub.sim.aircraft import Ascend, Descend, Forward, Stop, Trajectory, Turn


@pytest.mark.parametrize(
    ("frame", "points"),
    [("body", [(1, 1, 0, 0, 0), (2, 2, 0, 0, 0)]), ("world", [(0, 10, 20, 30), (2, 12, 20, 30)])],
)
def test_synchronized_flight(task, frame, points):
    with task(aircraft={"one": AircraftConfig((10, 20, 30), dynamics="kinematic")}) as flight:
        flight.reset(seed=42)
        action = {"aircraft": {"one": Trajectory(points, frame=frame)}}
        _, info = flight.step_until_ready(action, max_steps=5)
        assert info["step"] == 5 and not info["ready"]["aircraft"]
        state, info = flight.step_until_ready(ids=["one"], max_steps=25)
        assert info["ready"]["aircraft"] == ["one"]
        assert state["aircraft"]["one"]["position"] == pytest.approx((12, 20, 30), abs=0.1)
        with pytest.raises(TypeError):
            flight.step_until_ready(ids="one")
        with pytest.raises(ValueError):
            flight.step_until_ready(max_steps=0)
        with pytest.raises(KeyError):
            flight.step_until_ready(module="missing")


def test_turn_beyond_half_circle_and_climb(task):
    with task(aircraft={"one": AircraftConfig((10, 20, 30), dynamics="kinematic")}) as flight:
        flight.reset(seed=42)
        for cmd, target in [
            (Turn(1.5 * math.pi), (10, 20, 30)),
            (Ascend(2), (10, 20, 32)),
            (Forward(3), (10, 17, 32)),
            (Descend(1), (10, 17, 31)),
            (Stop(), (10, 17, 31)),
        ]:
            state, info = flight.step_until_ready({"aircraft": {"one": cmd}}, max_steps=120)
            assert info["ready"]["aircraft"] == ["one"]
            assert state["aircraft"]["one"]["position"] == pytest.approx(target, abs=0.4)
            assert state["aircraft"]["one"]["yaw"] == pytest.approx(-math.pi / 2, abs=0.02)


def test_invalid_flight_plans():
    for command in (Turn, Ascend, Descend, Forward):
        with pytest.raises(ValueError):
            command(math.inf)
    for command in (Ascend, Descend, Forward):
        with pytest.raises(ValueError):
            command(1, speed=0)
    for points in ([], [(0, 1)], [(0, 0, 0, 0), (0, 1, 2, 3)], [(1, 0, math.nan, 0)]):
        with pytest.raises(ValueError):
            Trajectory(points)
    with pytest.raises(ValueError):
        Trajectory([(1, 2, 3, 4)], acceptance_radius=0)
