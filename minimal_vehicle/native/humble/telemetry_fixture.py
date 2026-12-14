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

MOUNT_X, MOUNT_Y = 0.15699, 0.00201
PERIOD_NS = 125_000_000
YAW_RATE = 0.008 / 0.125
BINS = 675  # N10Plus at 8 Hz
RAYS = 720


def room_range(yaw: float, angle: float) -> float:
    """Rotate the laser lever arm around the body, then cast a ray in the room."""
    x = math.cos(yaw) * MOUNT_X - math.sin(yaw) * MOUNT_Y
    y = math.sin(yaw) * MOUNT_X + math.cos(yaw) * MOUNT_Y
    dx, dy = math.cos(yaw + angle), math.sin(yaw + angle)
    distance = math.inf
    for wall in (-2.3, 3.1):
        t = (wall - x) / dx if dx else -1
        if t > 0 and -2 < y + t * dy < 2.7:
            distance = min(distance, t)
    for wall in (-2, 2.7):
        t = (wall - y) / dy if dy else -1
        if t > 0 and -2.3 < x + t * dx < 3.1:
            distance = min(distance, t)
    return distance


def room_sweep(index: int, end_ns: int, *, stopped: bool = False):
    from lslidar_msgs.msg import TimedBeam, TimedSweep

    sweep = TimedSweep(
        source="fixture",
        frame_id="fixture_laser",
        circle=index + 1,
        projection_bins=BINS,
        end_time=end_ns / 10**9,
    )
    for i in range(RAYS):
        # Clockwise acquisition. Rotation is continuous over the entire sweep.
        age = (RAYS - 1 - i) * 0.125 / RAYS
        angle = -math.tau * i / RAYS
        yaw = 12 * 0.008 if stopped else index * 0.008 - age * YAW_RATE
        distance = room_range(yaw, angle)
        packet, group = divmod(i, 16)
        received = sweep.end_time - (RAYS - 16 - 16 * packet) * 0.125 / RAYS
        for echo in (0, 1):
            sweep.beams.append(
                TimedBeam(
                    packet=(index * RAYS) // 16 + packet + 1,
                    group=group,
                    echo=echo,
                    angle=angle,
                    start_angle=packet * 800,
                    end_angle=packet * 800 + 750,
                    raw_mm=0 if echo else round(distance * 1000),
                    time=sweep.end_time - age,
                    received_at=received,
                    state=TimedBeam.UNKNOWN if echo else TimedBeam.HIT,
                )
            )
    return sweep


def main() -> None:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from lslidar_msgs.msg import CompensatedSweep, TimedSweep
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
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
    scans = node.create_publisher(
        TimedSweep, "/telemetry_fixture/timed_sweep", qos_profile_sensor_data
    )
    wheels = node.create_publisher(Odometry, "/telemetry_fixture/wheel", qos_profile_sensor_data)
    odom, frames = [], []
    node.create_subscription(Odometry, "/odom_combined", odom.append, 10)
    node.create_subscription(CompensatedSweep, "/lidar/compensated_sweep", frames.append, 10)
    imus = node.create_publisher(Imu, "/telemetry_fixture/imu", qos_profile_sensor_data)
    rows = []
    node.create_subscription(
        String, "/senior/vehicle_telemetry", lambda m: rows.append(json.loads(m.data)), 10
    )
    broadcaster = StaticTransformBroadcaster(node)
    transforms = []
    for frame, x, y, roll in (
        ("fixture_laser", MOUNT_X, MOUNT_Y, 0.0),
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
            "timed_sweep_topic:=/telemetry_fixture/timed_sweep",
            "-p",
            "wheel_topic:=/telemetry_fixture/wheel",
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
        wait_for(
            lambda: (
                all(pub.get_subscription_count() for pub in (scans, imus, wheels))
                and node.count_publishers("/odom_combined")
                and node.count_publishers("/senior/vehicle_telemetry")
                and node.count_publishers("/lidar/compensated_sweep")
            )
        )
        # Allow transient-local static transforms to arrive before the first formula input.
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.02)
        wheel = Odometry()
        wheel.header.frame_id = "odom"
        wheel.child_frame_id = "base_footprint"  # No translation during pure body yaw.
        wheel.twist.twist.angular.z = YAW_RATE
        imu = Imu()
        imu.header.frame_id = "fixture_imu"
        # world_from_body = pitch(.23) * roll(-.13), body_from_imu = roll(.6).
        # Hence world_from_imu = pitch(.23) * roll(.47).
        imu.orientation.x = math.cos(0.23 / 2) * math.sin(0.47 / 2)
        imu.orientation.y = math.sin(0.23 / 2) * math.cos(0.47 / 2)
        imu.orientation.z = -math.sin(0.23 / 2) * math.sin(0.47 / 2)
        imu.orientation.w = math.cos(0.23 / 2) * math.cos(0.47 / 2)
        imu.angular_velocity.y = YAW_RATE * math.sin(0.6)
        imu.angular_velocity.z = YAW_RATE * math.cos(0.6)

        def publish_motion(stamp_ns):
            wait_for(lambda: node.get_clock().now().nanoseconds >= stamp_ns)
            wheel.header.stamp.sec, wheel.header.stamp.nanosec = divmod(stamp_ns, 10**9)
            wheels.publish(wheel)
            imu.header.stamp = wheel.header.stamp
            imus.publish(imu)
            wait_for(lambda: odom and odom[-1].header.stamp == imu.header.stamp)

        # An eighth of a second is exactly representable in float64 ROS seconds.
        start = node.get_clock().now().nanoseconds // PERIOD_NS * PERIOD_NS
        publish_motion(start - 10_000_000)
        publish_motion(start)
        for index in range(13):
            end = start + (index + 1) * PERIOD_NS
            sweep = room_sweep(index, end)
            if index == 12:
                # The unavailable sentinel must not become a flat body attitude.
                imu.orientation_covariance[0] = -1.0
            publish_motion(end + 1_000_000)
            scans.publish(sweep)
            wait_for(lambda i=index: len(rows) > i and len(frames) > i)
            row, frame = rows[index], frames[index]
            assert int(row["interval_end_ns"]) == end
            if index < 12:
                assert row["imu_stamp_ns"] == str(end + 1_000_000), row
                assert abs(row["pitch_rad"] - 0.23) < 1e-9, row
                assert abs(row["roll_rad"] + 0.13) < 1e-9, row
            assert frame.raw.circle == index + 1 and len(frame.beams) == 2 * RAYS
            assert frame.header == frame.projection.header
            assert frame.header.frame_id == "base_footprint"
            assert frame.header.stamp.sec * 10**9 + frame.header.stamp.nanosec == end
            assert len(frame.projection.ranges) == BINS
            # Final hit is at the reference time. Its origin is exactly the mount.
            hit, raw = frame.beams[-2], sweep.beams[-2]
            assert hit.geometry_valid and not frame.beams[-1].geometry_valid
            assert abs(hit.origin_x - MOUNT_X) < 1e-9 and abs(hit.origin_y - MOUNT_Y) < 1e-9
            x = MOUNT_X + raw.raw_mm * 0.001 * math.cos(raw.angle)
            y = MOUNT_Y + raw.raw_mm * 0.001 * math.sin(raw.angle)
            assert abs(hit.endpoint_x - x) < 1e-9 and abs(hit.endpoint_y - y) < 1e-9
            scan = frame.projection
            bucket = round((math.atan2(y, x) - scan.angle_min) / scan.angle_increment) % BINS
            assert 0 < scan.ranges[bucket] <= math.hypot(x, y) + 1e-6

        valid = [row for row in rows[:12] if row["vx_mps"] is not None]
        assert valid, "matcher produced no completed body-rate samples"
        for row in valid:
            assert int(row["interval_end_ns"]) - int(row["interval_start_ns"]) == PERIOD_NS
            assert abs(row["vx_mps"]) < 0.05, row
        # Karto may repeat a heading between quantized steps. Check the net turn.
        assert len(valid) == 11
        elapsed = len(valid) * PERIOD_NS * 1e-9
        turn = sum(row["wz_rad_s"] for row in valid) * PERIOD_NS * 1e-9
        assert abs(turn - YAW_RATE * elapsed) <= 0.005, valid
        assert rows[0]["reason"] == "initializing" and rows[0]["vx_mps"] is None
        assert rows[-1]["pitch_rad"] is None and rows[-1]["roll_rad"] is None
        # Stop in the same room and inject a body-Z offset through the tilted IMU.
        turning_rows = rows.copy()
        wheel.twist.twist.angular.z = 0.0
        for index in range(13, 37):
            end = start + (index + 1) * PERIOD_NS
            sweep = room_sweep(index, end, stopped=True)
            bias = math.radians(0.493893 + (-1) ** index * 0.019889)
            imu.angular_velocity.y = bias * math.sin(0.6)
            imu.angular_velocity.z = bias * math.cos(0.6)
            publish_motion(end + 1_000_000)
            scans.publish(sweep)
            wait_for(lambda i=index: len(rows) > i and len(frames) > i)
        assert odom[-1].twist.twist.angular.z == 0.0
        assert rows[-1]["imu_yaw"]["rad"] == rows[-5]["imu_yaw"]["rad"]
        args.output.write_text("".join(json.dumps(row) + "\n" for row in turning_rows))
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
