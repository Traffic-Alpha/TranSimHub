import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from tshub.sim.vehicle import Waypoints
from tshub.sim.vehicle.actions.base import VehicleBehavior
from tshub.sim.vehicle.actions.tracking import BicycleParams, IdealTracker, Plan
from tshub.sim.vehicle.actions.tracking.bicycle import BicycleTracker
from tshub.sim.vehicle.state import VehicleState


class TestBehavior(unittest.TestCase):
    def test_bicycle_tracker_cruising_and_stop_in_place(self):
        tracker = BicycleTracker(length=5.0, **BicycleParams().__dict__)
        tracker.reset((0.0, 0.0, 0.0), 10.0)
        # Constant-speed cruising trajectory 10 m/s for 2.0s: last 0.67s must NOT emergency-brake!
        plan = Plan(Waypoints([(10.0, 0.0), (20.0, 0.0)], dt=1.0), 0.0, (0.0, 0.0, 0.0))
        speeds = []
        for k in range(20):
            _, v = tracker.step(plan, k * 0.1, 0.1)
            speeds.append(v)
        self.assertGreater(speeds[-1], 8.5)

        # Short-horizon 1-waypoint plan (0.2s < 1/k_speed=0.67s)
        tracker.reset((0.0, 0.0, 0.0), 10.0)
        short = Plan(Waypoints([(2.0, 0.0)], dt=0.2), 0.0, (0.0, 0.0, 0.0))
        _, v_short = tracker.step(short, 0.0, 0.1)
        self.assertGreater(v_short, 9.0)

        # All-coincident stop-in-place trajectory must apply hard braking (-max_decel)
        tracker.reset((0.0, 0.0, 0.0), 4.0)
        stop_plan = Plan(Waypoints([(0.0, 0.0), (0.0, 0.0)], dt=0.5), 0.0, (0.0, 0.0, 0.0))
        _, v_after = tracker.step(stop_plan, 0.0, 0.5)
        self.assertLess(v_after, 1.5)

    def test_vehicle_behavior_decelerate_does_not_launch_stopped_car_and_disallow_all(self):
        class _DummyBehavior(VehicleBehavior):
            def execute(self, state, **kwargs):
                return None

        sumo = MagicMock()
        sumo.edge.getLaneNumber.return_value = 2
        sumo.vehicle.getVehicleClass.return_value = "passenger"
        sumo.vehicle.getAllowedSpeed.return_value = 15.0
        sumo.lane.getDisallowed.return_value = ("passenger", "bus")
        clock = SimpleNamespace(step_s=0.1)
        beh = _DummyBehavior("v0", sumo, clock, cache={})
        state = VehicleState(id="v0", road_id="E0", lane_id="E0_0", position=(10.0, 0.0), speed=0.0)
        beh.accelerate(state, accel=-4.5, min_speed=2.0)
        sumo.vehicle.slowDown.assert_called_with("v0", 0.0, duration=0.1)
        self.assertFalse(beh._allowed("E0", 1))


def test_ideal_plan_brakes_and_stops_beyond_last_point():
    tracker = IdealTracker(length=5, max_decel=4)
    tracker.reset((0, 0, 0), 4)
    plan = Plan(Waypoints([(4, 0), (8, 0)], dt=1), 0, (0, 0, 0))
    pose, speed = tracker.step(plan, 1.5, 1)
    assert speed == 2 and pose[0] > 8
    stopped, speed = tracker.step(plan, 2.5, 0.5)
    assert speed == 0 and stopped[0] > pose[0]
    assert tracker.step(plan, 3, 0.5) == (stopped, 0)
