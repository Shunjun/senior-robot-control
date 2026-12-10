"""One opt-in real Humble chassis PTY test, including the unchanged vendor EKF.

Source Humble, vendor dependencies and the built chassis overlay, then run on an
isolated nonzero domain: MINIMAL_VEHICLE_IMU_EKF_TEST=1 ROS_DOMAIN_ID=187 pytest
minimal_vehicle/tests/test_imu_ekf_ros.py -v. Never opens a vehicle serial port.
"""

import copy
import importlib.util
import math
import os
import pty
import select
import struct
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

from minimal_vehicle.imu_calibrate import CaptureConfig
from minimal_vehicle.imu_calibration import Calibration
from minimal_vehicle.imu_job_storage import JobHistory
from minimal_vehicle.imu_runtime import CalibrationApplication


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def slope(samples):
    if len(samples) < 20:
        raise AssertionError(f"insufficient real EKF samples: {len(samples)}")
    mean_t = sum(t for t, _ in samples) / len(samples)
    mean_y = sum(y for _, y in samples) / len(samples)
    return sum((t - mean_t) * (y - mean_y) for t, y in samples) / sum(
        (t - mean_t) ** 2 for t, _ in samples
    )


def packet(gyro=5, wheel=0):
    body = bytearray(
        b"\x7b\x00" + struct.pack(">hhhhhhhhhh", 0, 0, wheel, 0, 0, 16384, 0, 0, gyro, 24000)
    )
    checksum = 0
    for value in body:
        checksum ^= value
    return bytes(body + bytes((checksum, 0x7D)))


@unittest.skipUnless(
    os.environ.get("MINIMAL_VEHICLE_IMU_EKF_TEST") == "1"
    and importlib.util.find_spec("rclpy") is not None,
    "requires explicit isolated Humble, built chassis overlay and vendor underlay",
)
class HumbleChassisTests(unittest.TestCase):
    def test_raw_commit_replacement_one_ack_and_continuous_ekf(self):
        import rclpy
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Imu
        from turn_on_wheeltec_robot.msg import ImuCalibration

        self.assertIn(int(os.environ.get("ROS_DOMAIN_ID", "0")), range(1, 233))
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        master, slave = pty.openpty()
        processes = []
        rclpy.init(args=[])
        node = rclpy.create_node("imu_chassis_pty_test")
        raw, corrected, odom, ack, fused = [], [], [], [], []
        # Raw and corrected messages share the exact sample stamp.
        node.create_subscription(Imu, "/imu/data_raw", raw.append, 100)
        node.create_subscription(Imu, "/minimal_vehicle/imu_corrected", corrected.append, 100)
        node.create_subscription(Odometry, "/odom", odom.append, 100)
        node.create_subscription(ImuCalibration, "/minimal_vehicle/imu_applied", ack.append, qos)
        node.create_subscription(
            Odometry,
            "/imu_test/fused",
            lambda m: fused.append((time.monotonic(), yaw(m.pose.pose.orientation))),
            100,
        )
        publisher = node.create_publisher(ImuCalibration, "/minimal_vehicle/imu_calibration", qos)
        serial_output = bytearray()
        try:
            with tempfile.TemporaryDirectory(prefix="imu-chassis-pty-") as directory:
                log = Path(directory) / "driver.log"
                with log.open("w+") as output:
                    binary = (
                        Path(get_package_prefix("turn_on_wheeltec_robot"))
                        / "lib/turn_on_wheeltec_robot/wheeltec_robot_node"
                    )
                    driver = subprocess.Popen(
                        [
                            str(binary),
                            "--ros-args",
                            "-p",
                            f"usart_port_name:={os.ttyname(slave)}",
                            "-p",
                            "gyro_frame_id:=base_footprint",
                            "-p",
                            "odom_frame_id:=odom_combined",
                        ],
                        stdout=output,
                        stderr=subprocess.STDOUT,
                    )
                    processes.append(driver)
                    ekf_binary = (
                        Path(get_package_prefix("robot_localization"))
                        / "lib/robot_localization/ekf_node"
                    )
                    params = (
                        Path(get_package_share_directory("turn_on_wheeltec_robot"))
                        / "config/ekf.yaml"
                    )
                    ekf = subprocess.Popen(
                        [
                            str(ekf_binary),
                            "--ros-args",
                            "--params-file",
                            str(params),
                            "-p",
                            "imu0:=/minimal_vehicle/imu_corrected",
                            "-r",
                            "/odometry/filtered:=/imu_test/fused",
                        ],
                        stdout=output,
                        stderr=subprocess.STDOUT,
                    )
                    processes.append(ekf)
                    pids = [p.pid for p in processes]

                    def pump(seconds, gyro=5, wheel=0):
                        end = time.monotonic() + seconds
                        next_frame = 0.0
                        while time.monotonic() < end:
                            self.assertIsNone(driver.poll(), log.read_text())
                            self.assertIsNone(ekf.poll(), log.read_text())
                            now = time.monotonic()
                            if now >= next_frame:
                                os.write(master, packet(gyro, wheel))
                                next_frame = now + 0.05
                            rclpy.spin_once(node, timeout_sec=0.005)
                            if select.select([master], [], [], 0)[0]:
                                serial_output.extend(os.read(master, 4096))

                    os.write(master, b"\x7d")  # Vendor parser synchronizes after a tail.
                    pump(3)
                    self.assertGreater(len(raw), 10)
                    raw_by_stamp = {str(m.header.stamp): m for m in raw}
                    for message in corrected:
                        if str(message.header.stamp) in raw_by_stamp:
                            self.assertEqual(message, raw_by_stamp[str(message.header.stamp)])
                    self.assertFalse(ack)
                    fused.clear()
                    pump(6)
                    baseline = slope(fused)
                    self.assertGreater(abs(baseline), 0.0005)

                    config = CaptureConfig(
                        "fixture",
                        "/odom",
                        "/imu/data_raw",
                        Path(directory) / "vehicle.db",
                        "base_footprint",
                        None,
                    )
                    config.prepare_database()
                    history = JobHistory(config.output_path, config.robot_id, config.raw_topic)
                    application = CalibrationApplication(
                        config,
                        lambda fields: publisher.publish(ImuCalibration(**fields)),
                    )
                    application.select()
                    self.assertIsNone(application.desired)

                    def commit(job_id, bias):
                        record = Calibration(
                            "fixture",
                            "/imu/data_raw",
                            "base_footprint",
                            bias,
                            200,
                            10,
                            9.95,
                            9.95,
                            bias,
                            bias,
                            0,
                        )
                        state = history.read()
                        state["latest"] = job_id
                        history.complete(state, job_id, record)
                        identity = history.read()["jobs"][job_id]["calibration_id"]
                        application.select(identity)
                        self.assertEqual(application.desired["calibration_id"], str(identity))
                        return ImuCalibration(**application.desired)

                    first = commit("first", 5 * 0.00026644)
                    pump(2)
                    self.assertEqual(
                        [(m.calibration_id, m.request_token) for m in ack],
                        [(first.calibration_id, first.request_token)],
                    )
                    publisher.publish(first)
                    pump(1)
                    self.assertEqual(len(ack), 1)
                    fused.clear()
                    pump(6)
                    self.assertLess(abs(slope(fused)), abs(baseline) * 0.25)
                    second = commit("replacement", 3 * 0.00026644)
                    pump(2)
                    self.assertEqual(
                        [(m.calibration_id, m.request_token) for m in ack],
                        [
                            (first.calibration_id, first.request_token),
                            (second.calibration_id, second.request_token),
                        ],
                    )
                    self.assertAlmostEqual(raw[-1].angular_velocity.z, 5 * 0.00026644, places=7)
                    self.assertAlmostEqual(
                        corrected[-1].angular_velocity.z, 2 * 0.00026644, places=7
                    )
                    raw_by_stamp = {str(m.header.stamp): m for m in raw}
                    for message in corrected[-10:]:
                        original = raw_by_stamp[str(message.header.stamp)]
                        expected = copy.deepcopy(original)
                        expected.angular_velocity.z -= second.bias_z_rad_s
                        expected.orientation_covariance[0] = -1.0
                        self.assertEqual(message, expected)
                    self.assertEqual(odom[-1].twist.twist.angular.z, 0.0)
                    fused.clear()
                    pump(8, gyro=43, wheel=10)  # 0.01 rad/s real slow turn plus bias.
                    self.assertGreater(slope(fused), 0.007)
                    self.assertLess(slope(fused), 0.015)
                    self.assertAlmostEqual(odom[-1].twist.twist.angular.z, 0.01, places=6)
                    self.assertEqual([p.pid for p in processes], pids)
                    self.assertEqual(len(ack), 2)
                    # No command publisher exists. Any default outgoing speed remains zero.
                    for start in range(max(0, len(serial_output) - 10)):
                        frame = serial_output[start : start + 11]
                        if len(frame) == 11 and frame[0] == 0x7B and frame[-1] == 0x7D:
                            self.assertEqual(frame[3:9], bytes(6))
        finally:
            for process in reversed(processes):
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=4)
            node.destroy_node()
            rclpy.shutdown()
            os.close(master)
            os.close(slave)
