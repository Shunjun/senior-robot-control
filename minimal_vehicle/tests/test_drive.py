import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from minimal_vehicle.distance_limit import limit_linear
from minimal_vehicle.drive import Drive, DriveConfig, Velocity
from minimal_vehicle.ros_io import ScanSectors, publish_twist


class DistanceLimitTests(unittest.TestCase):
    def test_limits_and_fallback(self):
        for gear in range(1, 6):
            with self.subTest(gear=gear):
                requested = gear / 5
                distance = 0.5 * gear
                self.assertAlmostEqual(limit_linear(requested, 1, distance, None), requested)
                self.assertLess(limit_linear(requested, 1, distance - 0.01, None), requested)
        self.assertEqual(limit_linear(1, 1, 0.1, None), 0)
        self.assertAlmostEqual(limit_linear(1, 1, 0.3, None), 0.1)
        self.assertAlmostEqual(limit_linear(1, 1, 1.02, None), 0.4)
        self.assertAlmostEqual(limit_linear(1, 1, 1.15, None), 0.45)
        self.assertAlmostEqual(limit_linear(0.05, 1, 0.3, None), 0.05)
        self.assertAlmostEqual(limit_linear(0.4, 1, 1, None), 0.4)
        self.assertAlmostEqual(limit_linear(1, 1, 1.525, None), 0.6)
        self.assertEqual(limit_linear(1, 0, None, None), 0)


class DriveTests(unittest.TestCase):
    def setUp(self):
        self.messages = []
        self.drive = Drive(DriveConfig(0.4, 1.0, 0.5, 1.5, 0.3), self.messages.append)
        self.sectors = ScanSectors(0, 0.4, 0.4)

    def scan(self, ranges):
        scan = SimpleNamespace(
            angle_min=0.0,
            angle_increment=math.pi / 2,
            ranges=ranges,
            range_min=0.08,
            range_max=5.0,
        )
        self.drive.observe(*self.sectors.distances(scan))

    def test_direction_geometry_and_empty_replacement(self):
        self.drive.set_input(1, 0.25, "high")
        self.assertEqual(self.messages[-1], Velocity(1, 0.375))
        self.scan([0.3, 0.09, 0.1, 0.09, 0.15])
        self.assertAlmostEqual(self.messages[-1].linear, 0.025)
        self.assertEqual(self.messages[-1].turn, 0.375)
        self.drive.set_input(-1, 0, "high")
        self.assertEqual(self.messages[-1], Velocity(0, 0))

        # Reusing the observation has no clock or age dependency.
        with patch("time.monotonic", return_value=10**9):
            self.drive.set_input(1, 0, "high")
            self.assertAlmostEqual(self.messages[-1].linear, 0.025)

        self.scan([0.07, 0.09, 0.1])
        self.assertEqual(self.messages[-1], Velocity(1, 0))
        self.drive.set_input(-1, 0, "high")
        self.assertEqual(self.messages[-1], Velocity(0, 0))
        self.scan([math.inf, math.nan, 5.01])
        self.assertEqual(self.messages[-1], Velocity(-0.3, 0))

    def test_normalized_gears_reverse_constraint_and_twist_mapping(self):
        for linear, turn, gear, expected in (
            (0.5, -1, "low", Velocity(0.2, -0.5)),
            (0.5, -1, "high", Velocity(0.5, -1.5)),
            (-0.5, 1, "low", Velocity(-0.2, 0.5)),
            (-0.5, 1, "high", Velocity(-0.3, 1.5)),
            (0, 1, "high", Velocity(0, 1.5)),
        ):
            with self.subTest(linear=linear, turn=turn, gear=gear):
                self.drive.set_input(linear, turn, gear)
                self.assertEqual(self.messages[-1], expected)
        publisher = SimpleNamespace(publish=self.messages.append)
        publish_twist(
            publisher,
            lambda: SimpleNamespace(
                linear=SimpleNamespace(x=0, y=0, z=0),
                angular=SimpleNamespace(x=0, y=0, z=0),
            ),
            self.messages[-1],
        )
        self.assertEqual(vars(self.messages[-1].linear), {"x": 0, "y": 0, "z": 0})
        self.assertEqual(vars(self.messages[-1].angular), {"x": 0, "y": 0, "z": 1.5})
