"""Project IMU correction and default-vendor launch boundary contracts."""

import copy
import json
import os
import sqlite3
import subprocess
import sys
import tempfile
import unittest
from dataclasses import asdict
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

from minimal_vehicle.imu_calibration import Calibration


def profile(directory):
    config = Path(directory) / "vehicle.json"
    config.write_text(json.dumps({"robot_id": "robot", "odom_topic": "/odom"}))
    record = Calibration(
        robot_id="robot",
        source_topic="/imu/data_raw",
        frame_id="gyro_link",
        bias_z_rad_s=0.0013,
        sample_count=20,
        duration_seconds=1,
        stamp_span_seconds=0.95,
        receipt_span_seconds=0.95,
        minimum_rad_s=0.0012,
        maximum_rad_s=0.0014,
        stddev_rad_s=0.0001,
    )
    Path(str(config) + ".imu-calibration.json").write_text(json.dumps(asdict(record)))
    return config


def imu(rate, frame="gyro_link"):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=12, nanosec=34)),
        angular_velocity=SimpleNamespace(x=0.1, y=-0.2, z=rate),
        linear_acceleration=SimpleNamespace(x=0.3, y=-0.4, z=9.81),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.8, w=0.6),
        orientation_covariance=[0.0] * 8 + [1e-6],
        angular_velocity_covariance=[0.0] * 8 + [1e-6],
        linear_acceleration_covariance=[0.0] * 8 + [0.01],
    )


class Action:
    """Record arguments crossing the unavailable ROS launch API boundary."""

    def __init__(self, *args, **kwargs):
        self.args, self.kwargs = args, kwargs


def launch_modules():
    modules = {}
    for name, exports in {
        "launch": ("LaunchDescription",),
        "launch.actions": (
            "EmitEvent",
            "ExecuteProcess",
            "IncludeLaunchDescription",
            "RegisterEventHandler",
        ),
        "launch.event_handlers": ("OnProcessExit",),
        "launch.events": ("Shutdown",),
        "launch.launch_description_sources": ("PythonLaunchDescriptionSource",),
        "launch_ros.actions": ("Node",),
    }.items():
        module = ModuleType(name)
        for export in exports:
            setattr(module, export, type(export, (Action,), {}))
        modules[name] = module
    return modules


class CorrectionTests(unittest.TestCase):
    def test_saved_measurement_corrects_signed_slow_turn_without_touching_input(self):
        from minimal_vehicle.imu_correct import Correction

        with tempfile.TemporaryDirectory() as directory:
            correction = Correction.read(profile(directory))
            for raw, expected in ((0.0013, 0.0), (0.0033, 0.002), (-0.0007, -0.002)):
                source = imu(raw)
                before = copy.deepcopy(source)
                corrected = correction.transform(source)
                self.assertAlmostEqual(corrected.angular_velocity.z, expected)
                self.assertEqual(source, before)
                expected_message = copy.deepcopy(before)
                expected_message.angular_velocity.z = corrected.angular_velocity.z
                expected_message.orientation_covariance[0] = -1.0
                self.assertEqual(corrected, expected_message)
            for frame in ("other", ""):
                with self.subTest(frame=frame), self.assertRaisesRegex(ValueError, "frame"):
                    correction.transform(imu(0.0013, frame))

    def test_bad_profile_identity_and_source_feedback_fail_before_ros(self):
        from minimal_vehicle.imu_correct import Correction

        with tempfile.TemporaryDirectory() as directory:
            config = profile(directory)
            stored = Path(str(config) + ".imu-calibration.json")
            original = stored.read_bytes()
            for content in (
                None,
                b"broken",
                original.replace(b'"robot"', b'"other"'),
                original.replace(b"/imu/data_raw", b"/different_imu"),
            ):
                if content is None:
                    stored.unlink()
                else:
                    stored.write_bytes(content)
                with self.subTest(content=content), self.assertRaises((OSError, ValueError)):
                    Correction.read(config)
            stored.write_bytes(original)
            for options in (
                {"expected_frame_id": "other"},
                {"raw_topic": "minimal_vehicle/imu_corrected"},
            ):
                record = json.loads(original)
                record["source_topic"] = options.get("raw_topic", "/imu/data_raw")
                stored.write_text(json.dumps(record))
                config.write_text(
                    json.dumps(
                        {"robot_id": "robot", "odom_topic": "/odom", "imu_calibration": options}
                    )
                )
                with self.subTest(options=options), self.assertRaises(ValueError):
                    Correction.read(config)


class ChassisTests(unittest.TestCase):
    def test_selected_mode_has_one_ekf_and_reports_corrector_exit(self):
        from minimal_vehicle.chassis import build_launch_description

        share = Path("/vendor/share/turn_on_wheeltec_robot")
        with tempfile.TemporaryDirectory() as directory, patch.dict(sys.modules, launch_modules()):
            config = profile(directory)
            description, failures = build_launch_description(
                share, config_path=config, calibrated=True
            )
            actions = description.args[0]
            includes = [
                item for item in actions if type(item).__name__ == "IncludeLaunchDescription"
            ]
            self.assertEqual(
                [Path(item.args[0].args[0]).name for item in includes],
                ["base_serial.launch.py", "robot_mode_description.launch.py"],
            )
            nodes = [item for item in actions if type(item).__name__ == "Node"]
            self.assertEqual(len(nodes), 1)
            ekf = nodes[0].kwargs
            self.assertEqual(
                (ekf["package"], ekf["executable"], ekf["name"]),
                ("robot_localization", "ekf_node", "ekf_filter_node"),
            )
            self.assertEqual(ekf["remappings"], [("/odometry/filtered", "/odom_combined")])
            parameters = ekf["parameters"]
            self.assertEqual(parameters[0], str(share / "config/ekf.yaml"))
            self.assertEqual(
                parameters[1],
                {
                    "imu0": "/minimal_vehicle/imu_corrected",
                    "imu0_config": [False] * 11 + [True, False, False, False],
                },
            )
            processes = [item for item in actions if type(item).__name__ == "ExecuteProcess"]
            self.assertEqual(len(processes), 1)
            self.assertEqual(
                processes[0].kwargs["cmd"],
                [
                    sys.executable,
                    "-m",
                    "minimal_vehicle.imu_correct",
                    "--config",
                    str(config.resolve()),
                ],
            )
            handlers = [
                item.args[0] for item in actions if type(item).__name__ == "RegisterEventHandler"
            ]
            handler = next(
                item for item in handlers if item.kwargs["target_action"] is processes[0]
            )
            result = handler.kwargs["on_exit"](
                SimpleNamespace(returncode=1), SimpleNamespace(is_shutdown=False)
            )
            self.assertTrue(failures)
            self.assertEqual(type(result[0]).__name__, "EmitEvent")
            disabled, no_failures = build_launch_description(share)
            self.assertEqual(len(disabled.args[0]), 1)
            self.assertEqual(
                Path(disabled.args[0][0].args[0].args[0]).name, "turn_on_wheeltec_robot.launch.py"
            )
            self.assertEqual(no_failures, [])
            with sqlite3.connect(Path(directory) / "vehicle.db") as db:
                db.execute("DELETE FROM imu_calibrations")
            with self.assertRaises(FileNotFoundError):
                build_launch_description(share, config_path=config, calibrated=True)

    def test_installed_style_module_help_needs_no_ros(self):
        environment = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
        for module in ("imu_correct", "chassis"):
            result = subprocess.run(
                [sys.executable, "-B", "-m", f"minimal_vehicle.{module}", "--help"],
                capture_output=True,
                text=True,
                env=environment,
            )
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
