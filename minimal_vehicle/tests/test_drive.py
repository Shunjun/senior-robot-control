import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from minimal_vehicle.distance_limit import limit_linear
from minimal_vehicle.drive import ChassisLink, Drive, DriveConfig, Velocity
from minimal_vehicle.ros_io import RosIO, ScanSectors, publish_twist
from vehicle_core.sensor_policy import default_policy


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

    def test_new_chassis_generation_replaces_transport_and_discards_held_output(self):
        ros = RosIO.__new__(RosIO)
        ros._node, ros._twist_type, ros._publisher = Mock(), object, None
        retired = Mock()
        ros._receive_chassis_link("c10_20_1 connected", self.drive, retired)
        old = ros._publisher
        self.drive.set_input(1, 0, "high")

        # A depth-one status subscription can miss the disconnected update.
        ros._receive_chassis_link("c10_20_2 connected", self.drive, retired)
        self.assertEqual(self.drive.chassis_link, ChassisLink("c10_20_2", True))
        self.assertEqual(self.drive.velocity, Velocity())
        ros._node.destroy_publisher.assert_called_once_with(old)
        ros._node.create_publisher.assert_called_with(object, "/cmd_vel/c10_20_2", 1)
        self.assertEqual(retired.call_count, 2)

        self.drive.set_input(1, 0, "high")
        ros._receive_chassis_link("c10_20_2 connected", self.drive, retired)
        ros._receive_chassis_link("malformed", self.drive, retired)
        self.assertEqual(self.drive.velocity, Velocity(1, 0))
        self.assertEqual(retired.call_count, 2)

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

    @patch("time.monotonic", return_value=10)
    def test_projected_slope_and_real_wall_on_selected_arc(self, clock):
        import sys

        ros = RosIO.__new__(RosIO)
        ros._node = Mock()
        ros._node.get_clock().now().nanoseconds = 10**10
        ros._scan_type = ros._twist_type = object
        ros._sectors, ros._scan_qos = self.sectors, 1
        topic = "/minimal_vehicle/nav2/run_" + "a" * 32 + "/cmd_vel"
        self.drive.observe(0.08, 5)
        with (
            patch.dict("os.environ", SENIOR_TERRAIN_SWEEP="/test"),
            patch.dict(
                sys.modules,
                {"lslidar_msgs.msg": SimpleNamespace(TerrainRisk=object, TerrainCommand=object)},
            ),
            ros.navigation_output(self.drive, topic),
        ):
            project, permit, receive = [
                call.args[2] for call in ros._node.create_subscription.call_args_list
            ]
            twist = SimpleNamespace(linear=SimpleNamespace(x=0.2), angular=SimpleNamespace(z=0.4))
            scan = SimpleNamespace(
                angle_min=0.0,
                angle_increment=math.pi,
                range_min=0.0,
                range_max=100.0,
                ranges=[math.nan, 5.0],
            )
            scan.header = SimpleNamespace(
                frame_id="base_footprint", stamp=SimpleNamespace(sec=9, nanosec=900000000)
            )
            projection = SimpleNamespace(scan=scan, source="a", generation=1, epoch_only=False)
            project(projection)
            receive(twist)
            self.assertEqual(self.messages[-1], Velocity())
            decision = SimpleNamespace(
                sequence=1,
                issued=10**10,
                deadline=10100000000,
                source="a",
                generation=1,
                lidar_stamp=9900000000,
                depth_stamp=9900000000,
                twist=twist,
            )
            permit(decision)
            self.assertEqual(self.messages[-1], Velocity(0.2, 0.4))
            receive(SimpleNamespace(linear=SimpleNamespace(x=0.0), angular=SimpleNamespace(z=0.0)))
            receive(twist)
            permit(decision)
            decision.sequence += 1
            permit(decision)  # unseen older decision delivered after the server's zero
            self.assertEqual(self.messages[-1], Velocity())
            ros._node.get_clock().now().nanoseconds += 1
            decision.issued += 1
            decision.sequence += 1
            permit(decision)
            self.assertEqual(self.messages[-1], Velocity(0.2, 0.4))
            projection.generation += 1
            projection.epoch_only = True
            project(projection)
            self.assertEqual(self.messages[-1], Velocity())
            projection.epoch_only = False
            project(projection)
            decision.sequence += 1
            permit(decision)
            self.assertEqual(self.messages[-1], Velocity())
            decision.generation += 1
            decision.sequence += 1
            permit(decision)
            self.assertEqual(self.messages[-1], Velocity(0.2, 0.4))
            scan.ranges = [0.1, 5.0]
            scan.header.stamp.nanosec += 1
            project(projection)
            self.assertEqual(self.messages[-1], Velocity())
            scan.ranges = [math.nan, 5.0]
            scan.header.stamp.nanosec += 1
            project(projection)
            self.assertEqual(self.messages[-1], Velocity())
            decision.sequence += 1
            permit(decision)
            self.assertEqual(self.messages[-1], Velocity())
            decision.sequence += 1
            decision.lidar_stamp += 2
            permit(decision)
            self.assertEqual(self.messages[-1], Velocity(0.2, 0.4))
            clock.return_value += 0.11
            self.drive.refresh()
            self.assertEqual(self.messages[-1], Velocity())
        self.drive.set_input(1, 0, "high")
        self.assertEqual(self.messages[-1], Velocity())

    @patch("time.monotonic", return_value=10)
    def test_private_twist_units_limits_and_expiry(self, clock):
        ros = RosIO.__new__(RosIO)
        ros._node = Mock()
        ros._twist_type = object
        topic = "/minimal_vehicle/nav2/run_" + "a" * 32 + "/cmd_vel"
        self.drive.observe(5, 5)
        with ros.navigation_output(self.drive, topic) as run:
            args = ros._node.create_subscription.call_args.args
            receive = args[2]
            self.assertEqual(args, (object, topic, receive, 1))
            twist = SimpleNamespace(linear=SimpleNamespace(x=0.2), angular=SimpleNamespace(z=0.4))
            receive(twist)
            self.assertEqual(self.messages[-1], Velocity(0.2, 0.4))
            run.receive(2, -3)
            self.assertEqual(self.messages[-1], Velocity(1, -1.5))
            run.receive(-2, 3)
            self.assertEqual(self.messages[-1], Velocity(-0.3, 1.5))
            clock.return_value = 10.2
            self.drive.observe(5, 0.1)
            self.assertEqual(self.messages[-1], Velocity(0, 1.5))
            clock.return_value = 10.25
            self.drive.refresh()
            self.assertEqual(self.messages[-1], Velocity())
            receive(twist)
            self.assertEqual(self.messages[-1], Velocity(0.2, 0.4))
        self.assertEqual(self.messages[-1], Velocity())
        ros._node.destroy_subscription.assert_called_once_with(
            ros._node.create_subscription.return_value
        )
        receive(twist)
        self.assertEqual(self.messages[-1], Velocity())

    def test_manual_takeover_revokes_before_motion_and_release_does_not_resume(self):
        self.drive.observe(5, 5)
        old = self.drive.start_navigation()
        old.receive(0.2, 0)
        self.drive.stop()  # Web session closed without taking control.
        self.assertEqual(self.drive.velocity, Velocity(0.2, 0))
        self.drive.set_input(1, 0, "low")
        self.assertEqual(self.messages[-2:], [Velocity(), Velocity(0.4, 0)])
        old.receive(1, 0)
        self.assertEqual(self.drive.velocity, Velocity(0.4, 0))
        self.drive.stop()
        old.receive(1, 0)
        self.drive.refresh()
        self.assertEqual(self.drive.velocity, Velocity())
        self.drive.start_navigation().receive(0.1, 0)
        old.receive(1, 0)
        old.revoke()
        self.assertEqual(self.drive.velocity, Velocity(0.1, 0))

    def test_estop_reset_never_rearms_navigation(self):
        self.drive.observe(5, 5)
        run = self.drive.start_navigation()
        run.receive(0.2, 0.3)
        self.drive.estop()
        self.assertEqual(self.drive.velocity, Velocity())
        with self.assertRaises(RuntimeError):
            self.drive.start_navigation()
        self.assertTrue(self.drive.reset_estop(self.drive.estop_revision))
        run.receive(0.2, 0.3)
        self.drive.refresh()
        self.assertEqual(self.drive.velocity, Velocity())

    @patch("time.monotonic", return_value=10)
    def test_navigation_requires_fresh_directional_scan(self, clock):
        run = self.drive.start_navigation()
        run.receive(0.2, 0.3)
        self.assertEqual(self.drive.velocity, Velocity())
        self.drive.observe(5, 5)
        self.assertEqual(self.drive.velocity, Velocity(0.2, 0.3))
        for elapsed in (0.1, 0.2, 0.25, 0.3):
            clock.return_value = 10 + elapsed
            run.receive(0.2, 0.3)
            self.assertEqual(self.drive.velocity, Velocity(0.2, 0.3))
        clock.return_value = 10 + default_policy().hard_age_s
        run.receive(0.2, 0.3)
        self.assertEqual(self.drive.velocity, Velocity())
        self.scan([math.nan, math.inf, 5])
        self.assertEqual(self.drive.velocity, Velocity())
        run.receive(-0.2, 0.3)
        self.assertEqual(self.drive.velocity, Velocity(-0.2, 0.3))
        self.scan([])
        self.assertEqual(self.drive.velocity, Velocity())

    @patch("time.monotonic", return_value=10)
    def test_manual_hold_expiry_and_recovery(self, clock):
        for tick in range(7):
            clock.return_value = 10 + tick * 0.05
            if tick % 2 == 0:
                self.drive.set_input(1, 0.5, "low")
            self.drive.refresh()
            self.assertEqual(self.drive.velocity, Velocity(0.4, 0.25))

        clock.return_value = 10.5
        self.drive.observe(5, 5)
        self.drive.update_config(self.drive.config)
        self.drive.refresh()
        self.assertEqual(self.drive.velocity, Velocity(0.4, 0.25))
        clock.return_value = 10.55
        self.drive.refresh()
        self.assertEqual(self.drive.velocity, Velocity())
        self.drive.observe(5, 5)
        self.assertEqual(self.drive.velocity, Velocity())
        self.drive.set_input(-0.5, 0, "low")
        self.assertEqual(self.drive.velocity, Velocity(-0.2, 0))
        self.drive.stop()
        self.assertEqual(self.drive.velocity, Velocity())
