"""Opt-in, isolated Humble replay: two EKFs, synthetic sensors, no chassis or commands.

Run explicitly in a sourced ROS environment, on a free nonzero ROS_DOMAIN_ID:
MINIMAL_VEHICLE_IMU_EKF_TEST=1 ROS_DOMAIN_ID=187 python3 -B -m unittest discover \
    -s minimal_vehicle/tests -p test_imu_ekf_ros.py -v
"""

import importlib.util
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from minimal_vehicle.imu_calibration import Calibration, save_calibration
from minimal_vehicle.imu_correct import CORRECTED_TOPIC


def yaw(quaternion):
    return math.atan2(
        2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1 - 2 * (quaternion.y**2 + quaternion.z**2),
    )


def slope(samples, lower, upper):
    selected = [(stamp, angle) for stamp, angle in samples if lower <= stamp <= upper]
    if len(selected) < 20:
        raise AssertionError(
            f"insufficient actual EKF/TF samples in {lower}..{upper}: {len(selected)}"
        )
    mean_t = sum(item[0] for item in selected) / len(selected)
    mean_yaw = sum(item[1] for item in selected) / len(selected)
    return sum((stamp - mean_t) * (angle - mean_yaw) for stamp, angle in selected) / sum(
        (stamp - mean_t) ** 2 for stamp, _ in selected
    )


@unittest.skipUnless(
    os.environ.get("MINIMAL_VEHICLE_IMU_EKF_TEST") == "1"
    and importlib.util.find_spec("rclpy") is not None,
    "requires explicit isolated Humble ROS replay environment",
)
class HumbleImuReplayTests(unittest.TestCase):
    def test_static_drifting_yaw_is_excluded_and_signed_slow_turn_reaches_odom_and_tf(self):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        from tf2_msgs.msg import TFMessage

        self.assertTrue(
            1 <= int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 232,
            "select a free nonzero ROS_DOMAIN_ID; do not reuse the active vehicle domain",
        )
        raw_topic, wheel_topic = "/mv_imu_replay/raw", "/mv_imu_replay/wheel"
        bias = 0.0013316862
        processes, streams, samples = (
            [],
            [],
            {key: [] for key in ("baseline", "corrected", "baseline_tf", "corrected_tf")},
        )
        rclpy.init(args=[])
        node = rclpy.create_node("minimal_vehicle_imu_replay")
        try:
            with tempfile.TemporaryDirectory(prefix="minimal-imu-ekf-") as directory:
                root = Path(directory)
                config = root / "vehicle.json"
                config.write_text(
                    json.dumps(
                        {
                            "robot_id": "replay",
                            "odom_topic": wheel_topic,
                            "imu_calibration": {
                                "raw_topic": raw_topic,
                                "expected_frame_id": "base_footprint",
                            },
                        }
                    )
                )
                save_calibration(
                    Path(str(config) + ".imu-calibration.json"),
                    Calibration(
                        robot_id="replay",
                        source_topic=raw_topic,
                        frame_id="base_footprint",
                        bias_z_rad_s=bias,
                        sample_count=20,
                        duration_seconds=1,
                        stamp_span_seconds=0.95,
                        receipt_span_seconds=0.95,
                        minimum_rad_s=bias,
                        maximum_rad_s=bias,
                        stddev_rad_s=0,
                    ),
                )

                def start(command, label):
                    log = (root / f"{label}.log").open("w+")
                    streams.append(log)
                    processes.append(
                        subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
                    )

                start(
                    [
                        sys.executable,
                        "-B",
                        "-m",
                        "minimal_vehicle.imu_correct",
                        "--config",
                        str(config),
                    ],
                    "corrector",
                )
                for label in ("baseline", "corrected"):
                    parameters = {
                        "frequency": 30.0,
                        "sensor_timeout": 0.2,
                        "two_d_mode": True,
                        "publish_tf": True,
                        "map_frame": "map",
                        "odom_frame": "odom_combined",
                        "world_frame": "odom_combined",
                        "base_link_frame": "base_footprint",
                        "odom0": wheel_topic,
                        "odom0_config": [False] * 6
                        + [True, True, False, False, False, True, False, False, False],
                        "imu0": raw_topic if label == "baseline" else CORRECTED_TOPIC,
                        "imu0_config": [False] * 5
                        + [label == "baseline"]
                        + [False] * 5
                        + [True, False, False, False],
                        "imu0_relative": True,
                    }
                    params = root / f"{label}.yaml"
                    params.write_text(json.dumps({"/**": {"ros__parameters": parameters}}))
                    start(
                        [
                            "ros2",
                            "run",
                            "robot_localization",
                            "ekf_node",
                            "--ros-args",
                            "-r",
                            f"__ns:=/mv_imu_replay/{label}",
                            "-r",
                            "__node:=ekf_filter_node",
                            "--params-file",
                            str(params),
                            "-r",
                            f"odometry/filtered:=/mv_imu_replay/{label}_odom",
                            "-r",
                            f"/tf:=/mv_imu_replay/{label}_tf",
                        ],
                        label,
                    )

                raw_pub = node.create_publisher(Imu, raw_topic, 10)
                wheel_pub = node.create_publisher(Odometry, wheel_topic, 10)
                origin = node.get_clock().now().nanoseconds / 1e9

                def receive(label, stamp, rotation):
                    stamp_seconds = stamp.sec + stamp.nanosec / 1e9 - origin
                    samples[label].append((stamp_seconds, yaw(rotation)))

                for label in ("baseline", "corrected"):
                    node.create_subscription(
                        Odometry,
                        f"/mv_imu_replay/{label}_odom",
                        lambda msg, key=label: receive(
                            key, msg.header.stamp, msg.pose.pose.orientation
                        ),
                        qos_profile_sensor_data,
                    )

                    def tf_received(message, key=label + "_tf"):
                        for transform in message.transforms:
                            if transform.child_frame_id == "base_footprint":
                                receive(key, transform.header.stamp, transform.transform.rotation)

                    node.create_subscription(
                        TFMessage, f"/mv_imu_replay/{label}_tf", tf_received, 10
                    )

                wait_until = time.monotonic() + 10
                while min(raw_pub.get_subscription_count(), wheel_pub.get_subscription_count()) < 2:
                    self.assertLess(
                        time.monotonic(),
                        wait_until,
                        "sensor subscribers did not discover the isolated fixture",
                    )
                    self.assertTrue(
                        all(process.poll() is None for process in processes),
                        "ROS child exited during startup",
                    )
                    rclpy.spin_once(node, timeout_sec=0.05)
                origin = node.get_clock().now().nanoseconds / 1e9
                started = previous = time.monotonic()
                heading = 0.0
                while time.monotonic() - started < 12:
                    now = time.monotonic()
                    elapsed = now - started
                    rate = 0.0 if elapsed < 4 else 0.01 if elapsed < 8 else -0.01
                    heading += rate * (now - previous)
                    previous = now
                    stamp = node.get_clock().now().to_msg()
                    raw = Imu()
                    raw.header.stamp, raw.header.frame_id = stamp, "base_footprint"
                    raw.angular_velocity.z, raw.linear_acceleration.z = rate + bias, 9.81
                    raw.orientation.z = math.sin((heading + bias * elapsed) / 2)
                    raw.orientation.w = math.cos((heading + bias * elapsed) / 2)
                    raw.orientation_covariance[8] = raw.angular_velocity_covariance[8] = 1e-6
                    wheel = Odometry()
                    wheel.header.stamp, wheel.header.frame_id = stamp, "odom_combined"
                    wheel.child_frame_id = "base_footprint"
                    wheel.pose.pose.orientation.w = 1.0
                    wheel.twist.twist.angular.z = rate
                    wheel.twist.covariance[0] = wheel.twist.covariance[7] = wheel.twist.covariance[
                        35
                    ] = 1e-6
                    raw_pub.publish(raw)
                    wheel_pub.publish(wheel)
                    self.assertTrue(
                        all(process.poll() is None for process in processes),
                        "ROS child exited during replay",
                    )
                    until = time.monotonic() + 0.05
                    while time.monotonic() < until:
                        rclpy.spin_once(node, timeout_sec=max(0.0, until - time.monotonic()))
                metrics = {
                    key: {
                        "static": slope(rows, 1, 3.8),
                        "positive": slope(rows, 5, 7.8),
                        "negative": slope(rows, 9, 11.8),
                    }
                    for key, rows in samples.items()
                }
                print("actual_humble_imu_replay_rad_s=" + json.dumps(metrics), flush=True)
                for key in ("baseline", "baseline_tf"):
                    self.assertGreater(metrics[key]["static"], 0.0005)
                for key in ("corrected", "corrected_tf"):
                    self.assertLess(abs(metrics[key]["static"]), 0.0002)
                    self.assertAlmostEqual(metrics[key]["positive"], 0.01, delta=0.002)
                    self.assertAlmostEqual(metrics[key]["negative"], -0.01, delta=0.002)
        finally:
            for process in processes:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
            for process in processes:
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            for stream in streams:
                stream.seek(0)
                print(stream.read(), flush=True)
                stream.close()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    unittest.main()
