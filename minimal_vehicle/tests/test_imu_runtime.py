"""Project IMU correction and default-vendor launch boundary contracts."""

import json
import os
import runpy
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


class ApplicationTests(unittest.TestCase):
    def test_startup_commit_identity_and_memory_only_ack(self):
        from minimal_vehicle.imu_calibrate import CaptureConfig
        from minimal_vehicle.imu_runtime import CalibrationApplication

        with tempfile.TemporaryDirectory() as directory:
            config = CaptureConfig.read(profile(directory))
            config.prepare_database()
            sent = []
            app = CalibrationApplication(config, sent.append)
            app.select()
            self.assertEqual(len(sent), 1)
            first = dict(sent[-1])
            identity = int(first["calibration_id"])
            self.assertFalse(app.applied(identity))
            for change in ({"calibration_id": "wrong"}, {"request_token": "wrong"}):
                app.receive(SimpleNamespace(**{**first, **change}))
                self.assertFalse(app.applied(identity))
            app.receive(SimpleNamespace(**first))
            self.assertTrue(app.applied(identity))
            app.select(identity)
            self.assertEqual(len(sent), 1)
            restarted = CalibrationApplication(config, sent.append)
            restarted.select()
            restarted.receive(SimpleNamespace(**first))
            self.assertFalse(restarted.applied(identity))
            self.assertNotEqual(sent[-1]["request_token"], first["request_token"])
            with config.prepare_database().connect() as db:
                record_id = db.execute("SELECT max(id) FROM imu_calibrations").fetchone()[0]
            self.assertEqual(record_id, identity)


class ChassisTests(unittest.TestCase):
    def test_vehicle_model_loads_plain_urdf_without_xacro(self):
        modules = launch_modules()
        modules["launch.actions"].DeclareLaunchArgument = Action
        modules["launch.actions"].OpaqueFunction = Action
        substitutions = ModuleType("launch.substitutions")

        class LaunchConfiguration:
            def __init__(self, name):
                self.name = name

            def perform(self, context):
                return context[self.name]

        substitutions.LaunchConfiguration = LaunchConfiguration
        modules[substitutions.__name__] = substitutions
        ament = ModuleType("ament_index_python.packages")
        modules[ament.__name__] = ament
        with tempfile.TemporaryDirectory() as directory, patch.dict(sys.modules, modules):
            root = Path(directory)
            urdf = root / "urdf/senior_4wd_dl_robot.urdf"
            urdf.parent.mkdir()
            urdf.write_text('<robot name="senior_4wd_dl"><link name="base_link"/></robot>')
            (root / "vehicle.yaml").write_text("car_mode: senior_4wd_dl")
            (root / "models.yaml").write_text("robot_model: {senior_4wd_dl: {}}")
            ament.get_package_share_directory = lambda _: directory
            path = (
                Path(__file__).resolve().parents[2]
                / "driver/chassis/turn_on_wheeltec_robot/launch/robot_mode_description.launch.py"
            )
            launch = runpy.run_path(str(path))
            actions = launch["spawn_robot_nodes"](
                {
                    "wheeltec_param_yaml": str(root / "vehicle.yaml"),
                    "robot_model_yaml": str(root / "models.yaml"),
                    "car_mode": "",
                    "start_state_publisher": "true",
                }
            )
            publisher = next(
                item for item in actions if item.kwargs["name"] == "robot_state_publisher"
            )
            self.assertEqual(publisher.kwargs["arguments"], [str(urdf)])

    def test_default_has_one_ekf_and_no_correction_process(self):
        from minimal_vehicle.chassis import build_launch_description

        with tempfile.TemporaryDirectory() as directory, patch.dict(sys.modules, launch_modules()):
            share = Path(directory) / "vendor/share/turn_on_wheeltec_robot"
            (share / "config").mkdir(parents=True)
            vendor = {
                "imu0": "/imu/data_raw",
                "imu0_config": [False] * 5 + [True] + [False] * 5 + [True, False, False, False],
                "imu0_relative": True,
                "odom0": "/odom",
                "publish_tf": True,
                "base_link_frame": "base_footprint",
            }
            (share / "config/ekf.yaml").write_text(json.dumps(vendor))
            config = Path(directory) / "unread.json"
            description, failures = build_launch_description(share, config_path=config)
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
                },
            )
            effective = json.loads(Path(parameters[0]).read_text())
            effective.update(parameters[1])
            self.assertEqual(effective, {**vendor, "imu0": "/minimal_vehicle/imu_corrected"})
            processes = [item for item in actions if type(item).__name__ == "ExecuteProcess"]
            self.assertEqual(processes, [])
            self.assertNotIn("launch_arguments", includes[0].kwargs)
            self.assertFalse(config.exists())
            handlers = [
                item.args[0] for item in actions if type(item).__name__ == "RegisterEventHandler"
            ]
            handler = handlers[0]
            result = handler.kwargs["on_exit"](
                SimpleNamespace(returncode=1), SimpleNamespace(is_shutdown=False)
            )
            self.assertTrue(failures)
            self.assertEqual(type(result[0]).__name__, "EmitEvent")
            empty, _ = build_launch_description(share, config_path=config)
            self.assertEqual(len(empty.args[0]), len(actions))

    def test_installed_style_module_help_needs_no_ros(self):
        environment = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
        for module in ("chassis",):
            result = subprocess.run(
                [sys.executable, "-B", "-m", f"minimal_vehicle.{module}", "--help"],
                capture_output=True,
                text=True,
                env=environment,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertNotIn("--calibrated-imu", result.stdout)


if __name__ == "__main__":
    unittest.main()
