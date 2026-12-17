import unittest

from tshub import (
    AircraftConfig,
)
from tshub.sim.aircraft import Aircraft, Compass, Descend, Forward, Velocity
from tshub.sim.aircraft import Waypoints as AircraftWaypoints


class TestCompletion(unittest.TestCase):
    def test_aircraft_completion_no_off_by_one_lag(self):
        uav = Aircraft("u0", AircraftConfig(position=(0.0, 0.0, 20.0), dynamics="kinematic"))
        uav.set_command(Velocity(10.0, 0.0, 0.0, duration=1.0))
        uav.advance(1.0)
        state = uav.state()
        self.assertEqual(state.command_status, "reached")
        self.assertTrue(uav.ready)

    def test_aircraft_descend_below_min_altitude_completes(self):
        uav = Aircraft("u0", AircraftConfig(position=(0.0, 0.0, 3.0), dynamics="kinematic"))
        uav.set_command(Descend(10.0, speed=2.0))
        uav.advance(5.0)
        self.assertEqual(uav.state().command_status, "reached")
        self.assertGreaterEqual(uav.state().position[2], 0.0)

    def test_aircraft_validations_and_waypoint_segment_advance(self):
        with self.assertRaises(ValueError):
            Velocity(0.0, 5.0, frame="body", face_velocity=True)
        with self.assertRaises(ValueError):
            Forward(10.0, speed=0.0)
        with self.assertRaises((TypeError, ValueError)):
            Compass(5.0, 1.5)

        uav = Aircraft("u0", AircraftConfig(position=(0.0, 0.0, 20.0), dynamics="kinematic"))
        uav.set_command(
            AircraftWaypoints([(5.0, 0.0, 20.0), (10.0, 0.0, 20.0)], speed=15.0, acceptance_radius=0.05)
        )
        uav.advance(2.0)
        self.assertEqual(uav.state().command_status, "reached")
