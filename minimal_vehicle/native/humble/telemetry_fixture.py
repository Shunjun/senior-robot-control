"""Bounded offline ROS wiring check: synthetic room scans, raw IMU and static TF.

Run only in a dedicated ROS_DOMAIN_ID, with no hardware or other vehicle processes.
Does not start the Agent or change any IMU startup/calibration implementation.
"""

import argparse
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path


def room(x: float, y: float, yaw: float) -> list[float]:
    """Independent ray cast oracle, same asymmetric room as existing matcher tests."""
    ranges = []
    for index in range(720):
        angle = yaw - math.pi + index * 2 * math.pi / 720
        dx, dy = math.cos(angle), math.sin(angle)
        distance = math.inf
        for wall in (-2.3, 3.1):
            t = (wall - x) / dx if dx else -1
            if t > 0 and -2 < y + t * dy < 2.7:
                distance = min(distance, t)
        for wall in (-2, 2.7):
            t = (wall - y) / dy if dy else -1
            if t > 0 and -2.3 < x + t * dx < 3.1:
                distance = min(distance, t)
        ranges.append(distance)
    return ranges


def main() -> None:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import String
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--node", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not os.environ.get("ROS_DOMAIN_ID"):
        parser.error("choose an isolated ROS_DOMAIN_ID explicitly")
    rclpy.init()
    node = rclpy.create_node("telemetry_offline_fixture")
    scans = node.create_publisher(LaserScan, "/telemetry_fixture/scan", qos_profile_sensor_data)
    imus = node.create_publisher(Imu, "/telemetry_fixture/imu", qos_profile_sensor_data)
    rows = []
    node.create_subscription(
        String, "/senior/vehicle_telemetry", lambda m: rows.append(json.loads(m.data)), 10
    )
    broadcaster = StaticTransformBroadcaster(node)
    transforms = []
    for frame, x, y, roll in (
        ("fixture_laser", 0.15699, 0.00201, 0.0),
        ("fixture_imu", 0.0, 0.0, 0.6),
    ):
        transform = TransformStamped()
        transform.header.frame_id = "base_footprint"
        transform.child_frame_id = frame
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.x = math.sin(roll / 2)
        transform.transform.rotation.w = math.cos(roll / 2)
        transforms.append(transform)
    broadcaster.sendTransform(transforms)
    process = subprocess.Popen(
        [
            str(args.node.resolve()),
            "--ros-args",
            "-p",
            "scan_topic:=/telemetry_fixture/scan",
            "-p",
            "raw_imu_topic:=/telemetry_fixture/imu",
        ],
        start_new_session=True,
    )

    def wait_for(predicate, seconds=10):
        end = time.monotonic() + seconds
        while not predicate():
            if process.poll() is not None:
                raise AssertionError("telemetry node exited")
            if time.monotonic() >= end:
                raise AssertionError("fixture timed out")
            rclpy.spin_once(node, timeout_sec=0.02)

    try:
        wait_for(lambda: scans.get_subscription_count() and imus.get_subscription_count())
        # Allow transient-local static transforms to arrive before the first formula input.
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.02)
        imu = Imu()
        imu.header.frame_id = "fixture_imu"
        imu.header.stamp.sec = 1700000000
        imu.header.stamp.nanosec = 11111111
        # world_from_body = pitch(.23) * roll(-.13), body_from_imu = roll(.6).
        # Hence world_from_imu = pitch(.23) * roll(.47).
        imu.orientation.x = math.cos(0.23 / 2) * math.sin(0.47 / 2)
        imu.orientation.y = math.sin(0.23 / 2) * math.cos(0.47 / 2)
        imu.orientation.z = -math.sin(0.23 / 2) * math.sin(0.47 / 2)
        imu.orientation.w = math.cos(0.23 / 2) * math.cos(0.47 / 2)
        imus.publish(imu)
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.02)
        for index in range(12):
            scan = LaserScan()
            scan.header.frame_id = "fixture_laser"
            stamp = 1700000000000000000 + index * 125000003
            scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(stamp, 10**9)
            scan.angle_min = -math.pi
            scan.angle_increment = 2 * math.pi / 720
            scan.range_min, scan.range_max = 0.08, 8.0
            # Pure body yaw; sensor origin moves around the offset installation.
            yaw = index * 0.008
            x = math.cos(yaw) * 0.15699 - math.sin(yaw) * 0.00201
            y = math.sin(yaw) * 0.15699 + math.cos(yaw) * 0.00201
            scan.ranges = room(x, y, yaw)
            scans.publish(scan)
            wait_for(lambda expected=index + 1: len(rows) >= expected)
        valid = [row for row in rows if row["vx_mps"] is not None]
        assert valid, "matcher produced no completed body-rate samples"
        for row in valid:
            assert int(row["interval_end_ns"]) - int(row["interval_start_ns"]) == 125000003
            assert abs(row["vx_mps"]) < 0.05, row
            assert abs(row["wz_rad_s"] - 0.008 / 0.125000003) < 0.05, row
            assert row["imu_stamp_ns"] == "1700000000011111111", row
            assert abs(row["pitch_rad"] - 0.23) < 1e-9 and abs(row["roll_rad"] + 0.13) < 1e-9, row
        assert rows[0]["reason"] == "initializing" and rows[0]["vx_mps"] is None
        # ROS's explicit unavailable orientation must not become a flat body attitude.
        imu.orientation_covariance[0] = -1.0
        imus.publish(imu)
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.02)
        stamp = 1700000000000000000 + 12 * 125000003
        scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(stamp, 10**9)
        scans.publish(scan)
        wait_for(lambda: len(rows) >= 13)
        assert rows[-1]["pitch_rad"] is None and rows[-1]["roll_rad"] is None
        args.output.write_text("".join(json.dumps(row) + "\n" for row in rows))
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
