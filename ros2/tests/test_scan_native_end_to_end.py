"""Actual native raw receipt, Python filter and native matcher integration."""

import os
import signal
import subprocess
import time
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get("SENIOR_SCAN_EPOCH_LIVE") != "1", reason="explicit ROS integration only"
)


def test_native_display_observations_without_slam(native_scan_process):
    import asyncio

    rclpy = pytest.importorskip("rclpy")
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from senior_robot.agent_adapter import AdapterCore
    from senior_robot.local_observations import bind_local_observations
    from sensor_msgs.msg import LaserScan
    from test_scan_epoch_live import _room_scan

    from vehicle_core.state_messages import StateReply

    rclpy.init()
    producer = rclpy.create_node("actual_raw_fixture")
    reader = rclpy.create_node("local_display_fixture")
    foreign = rclpy.create_node("foreign_odometry_fixture")
    executor = SingleThreadedExecutor()
    try:
        if not reader.has_parameter("use_sim_time"):
            reader.declare_parameter("use_sim_time", False)
        executor.add_node(producer)
        executor.add_node(reader)
        executor.add_node(foreign)
        laser = producer.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        wheel = producer.create_publisher(Odometry, "/display/odom", qos_profile_sensor_data)
        samples = bind_local_observations(
            reader,
            wheel_topic="/display/odom",
            wheel_writer="actual_raw_fixture",
            wheel_namespace="/",
        )
        scan = _room_scan()
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = "odom_combined", "base_footprint"
        odom.pose.pose.position.x = 1.25
        odom.pose.pose.orientation.w = 1.0

        def spin(wheel_publisher):
            assert native_scan_process.poll() is None
            scan.header.stamp = producer.get_clock().now().to_msg()
            laser.publish(scan)
            if wheel_publisher is not None:
                odom.header.stamp = producer.get_clock().now().to_msg()
                wheel_publisher.publish(odom)
            for _ in range(6):
                executor.spin_once(timeout_sec=0.01)

        timeout = time.monotonic() + 10
        while time.monotonic() < timeout:
            spin(wheel)
            current = samples.current()
            if current is not None and current.odometry is not None and current.lidar is not None:
                break
        else:
            raise AssertionError("both native observation inputs did not reach the consumer")

        def state():
            return StateReply(
                v=1,
                ok=True,
                sampled_at=time.monotonic(),
                localized=False,
                safety_clear=False,
                manual_driving=False,
                map_id=None,
                reference_revision=None,
                execution_status="idle",
            )

        core = AdapterCore(
            robot_id="fixture",
            submit=lambda *_: None,
            disconnect=lambda _: None,
            request_exit=lambda: None,
            state_provider=state,
            local_observations=samples.current,
        )
        reply = asyncio.run(core.handle({"v": 1, "type": "state.get", "local_observations": True}))
        assert reply.map_id is None and not reply.navigation_ready
        assert reply.local_observations.odometry.pose.x == 1.25
        assert reply.local_observations.odometry.frame == "odom_combined"
        assert reply.local_observations.lidar.frame == scan.header.frame_id
        assert reply.local_observations.lidar.points
        initial_source = reply.local_observations.odometry.source_id

        producer.destroy_publisher(wheel)
        wrong_wheel = foreign.create_publisher(Odometry, "/display/odom", qos_profile_sensor_data)
        odom.pose.pose.position.x = -99.0
        timeout = time.monotonic() + 4
        while time.monotonic() < timeout:
            spin(wrong_wheel)
            current = samples.current()
            if current is not None and current.odometry is not None:
                assert current.odometry.pose.x == 1.25
            if current is not None and current.odometry is None and current.lidar is not None:
                break
        else:
            raise AssertionError("the foreign wheel source did not retire the previous pose")

        foreign.destroy_publisher(wrong_wheel)
        wheel = producer.create_publisher(Odometry, "/display/odom", qos_profile_sensor_data)
        odom.pose.pose.position.x = 2.5
        timeout = time.monotonic() + 4
        while time.monotonic() < timeout:
            spin(wheel)
            current = samples.current()
            if current is not None and current.odometry is not None:
                assert current.odometry.pose.x == 2.5
                assert current.odometry.source_id != initial_source
                break
        else:
            raise AssertionError("the configured replacement wheel publisher did not recover")
    finally:
        if hasattr(reader, "_native_receipt_group"):
            reader._native_receipt_group.close()
        executor.shutdown()
        reader.destroy_node()
        producer.destroy_node()
        foreign.destroy_node()
        rclpy.shutdown()


def test_real_native_scan_filter_receipt_reaches_matcher(native_scan_process, tmp_path):
    rclpy = pytest.importorskip("rclpy")
    from geometry_msgs.msg import TransformStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from senior_interfaces.msg import BoundedRawLaserScan, FencedFilteredScan, ScanMotion
    from senior_perception.scan_adapter import ScanAdapter
    from sensor_msgs.msg import LaserScan
    from test_scan_epoch_live import _room_scan
    from tf2_ros import StaticTransformBroadcaster

    params = Path(__file__).parents[2] / "ros2/src/senior_sim/config/simulation_motion.yaml"
    with (tmp_path / "native-matcher.log").open("w", encoding="utf-8") as log:
        process = subprocess.Popen(
            [
                "ros2",
                "run",
                "senior_motion_estimation",
                "scan_motion_node",
                "--ros-args",
                "--params-file",
                str(params),
                "-p",
                "use_sim_time:=false",
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        adapter = producer = executor = None
        try:
            rclpy.init()
            producer = rclpy.create_node("actual_raw_fixture")
            adapter = ScanAdapter(
                parameter_overrides=[
                    Parameter("transform_static", value=True),
                    Parameter("self_mask_calibrated", value=True),
                ]
            )
            executor = SingleThreadedExecutor()
            executor.add_node(producer)
            executor.add_node(adapter)
            publisher = producer.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
            filtered, motions, raw_captures = [], [], []
            producer.create_subscription(
                BoundedRawLaserScan,
                "/safety/raw/scan",
                raw_captures.append,
                qos_profile_sensor_data,
            )
            producer.create_subscription(
                FencedFilteredScan,
                "/perception/scan_filtered",
                filtered.append,
                qos_profile_sensor_data,
            )
            producer.create_subscription(ScanMotion, "/motion/scan", motions.append, 10)
            broadcaster = StaticTransformBroadcaster(producer)
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = "base_link", "laser_link"
            transform.transform.rotation.w = 1.0
            adapter.buffer.set_transform_static(transform, "fixture")
            broadcaster.sendTransform(transform)
            scan = _room_scan()
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline and not any(item.valid for item in motions):
                assert process.poll() is None and native_scan_process.poll() is None
                scan.header.stamp = producer.get_clock().now().to_msg()
                publisher.publish(scan)
                for _ in range(5):
                    executor.spin_once(timeout_sec=0.01)
            assert any(item.valid for item in motions), [
                (item.valid, item.reason) for item in motions[-10:]
            ]
            assert any(item.owner.valid and item.body.raw_capture.valid for item in filtered)
            valid = next(item for item in reversed(filtered) if item.owner.valid)
            assert valid.body.raw_capture.frame_id == "laser_link"
            assert valid.body.raw_capture.raw_gid and valid.body.raw_capture.received_steady_ns > 0
            for motion in (item for item in motions if item.valid):
                assert motion.interval_start == motion.first_capture.stamp
                assert motion.header.stamp == motion.second_capture.stamp
                for capture in (motion.first_capture, motion.second_capture):
                    assert any(item.capture == capture for item in raw_captures)
                    stamp_ns = capture.stamp.sec * 1_000_000_000 + capture.stamp.nanosec
                    ros_ns = capture.received_ros.sec * 1_000_000_000 + capture.received_ros.nanosec
                    assert capture.sample_steady_ns == capture.received_steady_ns - (
                        ros_ns - stamp_ns
                    )
            motions.clear()
            scan.time_increment = 0.001
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline and not any(not item.valid for item in motions):
                scan.header.stamp = producer.get_clock().now().to_msg()
                publisher.publish(scan)
                for _ in range(5):
                    executor.spin_once(timeout_sec=0.01)
            assert any(not item.valid for item in motions)
        finally:
            if executor is not None:
                executor.shutdown()
            if adapter is not None:
                adapter.destroy_node()
            if producer is not None:
                producer.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
