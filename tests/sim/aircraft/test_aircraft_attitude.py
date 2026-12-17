"""Multirotor attitude from the cascaded controller (tshub.sim.aircraft.dynamics.multirotor)."""

import math
import unittest

from tshub.sim.aircraft import Aircraft, Compass, MultirotorParams, Velocity
from tshub.sim.config import AircraftConfig

MAX_TILT = MultirotorParams().max_tilt
DRAG = MultirotorParams().drag


def drone(**config):
    return Aircraft("d", AircraftConfig(position=(0.0, 0.0, 30.0), **config))


def cruising_east(speed=12.0):
    """A drone that has settled at ``speed`` m/s eastward."""
    aircraft = drone()
    aircraft.set_command(Velocity(speed, 0.0))
    aircraft.advance(30.0)
    return aircraft


class TestAircraftAttitude(unittest.TestCase):
    def test_hover_is_level(self):
        aircraft = drone()
        aircraft.advance(1.0)
        state = aircraft.state()
        self.assertEqual((state.pitch, state.roll), (0.0, 0.0))
        self.assertEqual(state.command, "Hold")

    def test_forward_flight_lowers_nose(self):
        aircraft = drone()
        aircraft.set_command(Velocity(12.0, 0.0))  # accelerate east, nose east
        aircraft.advance(0.3)
        self.assertLess(aircraft.body.pitch, -math.radians(10))
        self.assertAlmostEqual(aircraft.body.roll, 0.0)

    def test_cruise_tilt_balances_drag(self):
        """匀速巡航时推力的水平分量只抵消阻力: tan(theta) = k_drag * v / g (见 multirotor.py 第 4 步)"""
        aircraft = cruising_east()
        self.assertAlmostEqual(aircraft.body.velocity[0], 12.0, places=3)
        self.assertAlmostEqual(aircraft.body.pitch, -math.atan(DRAG * 12.0 / 9.81), places=4)

    def test_left_acceleration_banks_left(self):
        aircraft = cruising_east()
        aircraft.set_command(Velocity(12.0, 6.0))  # 继续向东, 同时向北 (机头向东时是左侧) 加速
        aircraft.advance(0.3)
        self.assertGreater(aircraft.body.velocity[1], 0)
        self.assertLess(aircraft.body.roll, 0)  # left side down
        self.assertLessEqual(abs(aircraft.body.roll), MAX_TILT)
        self.assertAlmostEqual(aircraft.body.yaw, 0.0)  # 偏航与飞行方向独立

    def test_tilt_is_limited(self):
        aircraft = drone()
        aircraft.set_command(Velocity(-15.0, 15.0))
        for _ in range(20):
            aircraft.advance(0.1)
            self.assertLessEqual(max(abs(aircraft.body.pitch), abs(aircraft.body.roll)), MAX_TILT + 1e-9)

    def test_compass_faces_flight_direction(self):
        aircraft = drone()
        aircraft.set_command(Compass(10.0, 2))  # horizontal_movement: index 2 = 方位角 90° (+y)
        aircraft.advance(5.0)
        self.assertAlmostEqual(aircraft.body.yaw, math.pi / 2, places=3)
        self.assertLess(aircraft.body.pitch, 0)  # 机头朝向 +y, 向前飞时低头
        self.assertAlmostEqual(aircraft.body.roll, 0.0, places=3)

    def test_kinematic_is_always_level(self):
        aircraft = drone(dynamics="kinematic")
        aircraft.set_command(Velocity(10.0, 5.0))
        aircraft.advance(1.0)
        self.assertEqual((aircraft.body.pitch, aircraft.body.roll), (0.0, 0.0))
        self.assertAlmostEqual(math.hypot(*aircraft.body.velocity[:2]), math.hypot(10.0, 5.0))

    def test_cover_radius_follows_height(self):
        """相机地面覆盖半径 r = h * tan(FOV / 2)"""
        state = drone(camera_fov_deg=90.0).state()
        self.assertAlmostEqual(state.cover_radius, 30.0)


if __name__ == "__main__":
    unittest.main()
