"""Approved manual calibration behavior; no ROS installation or vehicle needed."""

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from minimal_vehicle.imu_calibrate import CaptureConfig, main
from minimal_vehicle.imu_calibration import StationaryCapture, load_calibration, save_calibration


def measurement():
    return StationaryCapture(robot_id="robot", source_topic="/imu/data_raw", duration=1, started=0)


def feed(capture, *, duplicate=False, count=20):
    for index in range(count):
        received = index / 20
        capture.observe_odometry(stamp_ns=index + 1, linear=0, angular=0, received=received)
        capture.observe_imu(
            stamp_ns=1_000_000_000 if duplicate else 1_000_000_000 + index * 50_000_000,
            frame_id="imu_link",
            gyro_z=0.0013 + (0.0001 if index % 2 else -0.0001),
            received=received,
        )


class CalibrationTests(unittest.TestCase):
    def test_capture_config_validation_does_not_create_or_import_data(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = root / "vehicle.json"
            config.write_text(json.dumps({"robot_id": "robot", "odom_topic": "/odom"}))
            CaptureConfig.read(config)
            self.assertEqual(list(root.iterdir()), [config])

    def test_stationary_median_persists_and_reopens_via_cli(self):
        capture = measurement()
        feed(capture)
        record = capture.finish(received=1)
        self.assertAlmostEqual(record.bias_z_rad_s, 0.0013)
        self.assertAlmostEqual(record.stddev_rad_s, 0.0001)
        self.assertEqual(record.sample_count, 20)
        with tempfile.TemporaryDirectory() as directory:
            config_path = Path(directory) / "vehicle.json"
            config_path.write_text(json.dumps({"robot_id": "robot", "odom_topic": "/odom"}))
            config = CaptureConfig.read(config_path)
            self.assertEqual(config.raw_topic, "/imu/data_raw")
            self.assertEqual(config.output_path, Path(directory).resolve() / "vehicle.db")
            with (
                patch.object(sys, "argv", ["calibrate", "--config", str(config_path)]),
                patch("minimal_vehicle.imu_calibrate.capture", return_value=record) as run,
                patch("builtins.print"),
            ):
                main()
            run.assert_called_once_with(config, 30.0)
            reopened = load_calibration(
                config.output_path,
                robot_id="robot",
                source_topic="/imu/data_raw",
                frame_id="imu_link",
            )
            self.assertEqual(reopened, record)
            config_path.write_text(
                json.dumps(
                    {
                        "robot_id": "robot",
                        "odom_topic": "/odom",
                        "imu_calibration": {
                            "raw_topic": "/other/imu",
                            "output_path": "custom.json",
                            "expected_frame_id": "sensor",
                        },
                    }
                )
            )
            custom = CaptureConfig.read(config_path)
            self.assertEqual(
                (custom.raw_topic, custom.output_path, custom.expected_frame_id),
                ("/other/imu", Path(directory).resolve() / "vehicle.db", "sensor"),
            )

    def test_motion_aborts_and_preserves_previous_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "profile.json"
            path.write_bytes(b"previous calibration")
            capture = measurement()
            feed(capture, count=10)
            with self.assertRaisesRegex(ValueError, "wheels moved"):
                capture.observe_odometry(stamp_ns=11, linear=0, angular=0.006, received=0.5)
            with self.assertRaisesRegex(ValueError, "wheels moved"):
                save_calibration(path, capture.finish(received=1))
            self.assertEqual(path.read_bytes(), b"previous calibration")

    def test_inadequate_samples_or_odometry_cannot_replace_previous_record(self):
        for scenario in ("too_few", "duplicate_imu", "short_span", "sparse_odom", "duplicate_odom"):
            with self.subTest(scenario=scenario), tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "profile.json"
                path.write_bytes(b"previous calibration")
                capture = measurement()
                with self.assertRaises(ValueError):
                    if scenario in ("too_few", "duplicate_imu"):
                        feed(
                            capture,
                            duplicate=scenario == "duplicate_imu",
                            count=5 if scenario == "too_few" else 20,
                        )
                        if scenario == "too_few":
                            capture.observe_odometry(stamp_ns=21, linear=0, angular=0, received=0.6)
                            capture.observe_odometry(
                                stamp_ns=22, linear=0, angular=0, received=0.95
                            )
                    elif scenario == "short_span":
                        for index in range(20):
                            received = index / 100
                            capture.observe_odometry(
                                stamp_ns=index + 1, linear=0, angular=0, received=received
                            )
                            capture.observe_imu(
                                stamp_ns=index + 1,
                                frame_id="imu_link",
                                gyro_z=0.0013,
                                received=received,
                            )
                        capture.observe_odometry(stamp_ns=21, linear=0, angular=0, received=0.6)
                        capture.observe_odometry(stamp_ns=22, linear=0, angular=0, received=0.95)
                    else:
                        capture.observe_odometry(stamp_ns=1, linear=0, angular=0, received=0)
                        capture.observe_odometry(
                            stamp_ns=1 if scenario == "duplicate_odom" else 2,
                            linear=0,
                            angular=0,
                            received=0.6,
                        )
                    save_calibration(path, capture.finish(received=1))
                self.assertEqual(path.read_bytes(), b"previous calibration")

    def test_record_identity_and_capture_frame_must_match(self):
        capture = measurement()
        feed(capture)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "profile.json"
            save_calibration(path, capture.finish(received=1))
            for robot, topic, frame in (
                ("other", "/imu/data_raw", "imu_link"),
                ("robot", "/other", "imu_link"),
                ("robot", "/imu/data_raw", "other"),
            ):
                with (
                    self.subTest(robot=robot, topic=topic, frame=frame),
                    self.assertRaises((OSError, ValueError)),
                ):
                    load_calibration(path, robot_id=robot, source_topic=topic, frame_id=frame)
            original = path.read_bytes()
            with self.assertRaisesRegex(ValueError, "frame"):
                capture.observe_imu(
                    stamp_ns=3_000_000_000, frame_id="other", gyro_z=0.0013, received=0.96
                )
            with self.assertRaises(ValueError):
                save_calibration(path, capture.finish(received=1))
            self.assertEqual(path.read_bytes(), original)

    def test_help_without_ros_or_cloud_token(self):
        environment = dict(os.environ)
        environment.pop("MINIMAL_VEHICLE_TOKEN", None)
        environment["PYTHONDONTWRITEBYTECODE"] = "1"
        result = subprocess.run(
            [sys.executable, "-m", "minimal_vehicle.imu_calibrate", "--help"],
            env=environment,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("--duration", result.stdout)


if __name__ == "__main__":
    unittest.main()
