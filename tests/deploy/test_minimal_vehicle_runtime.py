"""Real isolated process groups; fake only ROS/hardware and the cloud Agent."""

import importlib.util
import json
import os
import runpy
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import ModuleType
from types import SimpleNamespace as NS
from unittest.mock import patch

DEPLOY = Path(__file__).resolve().parents[2] / "deploy"


class StartupGateTest(unittest.TestCase):
    def test_linux_unreadable_main_identity_requires_a_process_check(self):
        supervisor = runpy.run_path(str(DEPLOY / "vehicle-supervise.py"))
        live_main_pids = supervisor["live_main_pids"]
        current = {"run_id": "old", "groups": [4472]}
        with (
            patch.object(sys, "platform", "linux"),
            patch.object(os, "getsid", return_value=4472) as session,
            patch.object(Path, "read_bytes", side_effect=PermissionError) as environ,
            patch.object(
                Path, "read_text", return_value="4472 (vehicle child) S 1 4472 4472"
            ) as stat,
        ):
            with self.assertRaisesRegex(OSError, "could not check.*4472"):
                live_main_pids(current)

            stat.return_value = "4472 (vehicle child) Z 1 4472 4472"
            self.assertEqual(live_main_pids(current), [])
            stat.return_value = "4472 (reused child) S 1 12 12"
            self.assertEqual(live_main_pids(current), [])
            environ.side_effect = FileNotFoundError
            stat.side_effect = FileNotFoundError
            with self.assertRaisesRegex(OSError, "could not check.*4472"):
                live_main_pids(current)
            session.side_effect = [4472, ProcessLookupError]
            self.assertEqual(live_main_pids(current), [])
            session.side_effect = None

            environ.side_effect = None
            environ.return_value = b"SENIOR_STARTUP_RUN=new\0"
            self.assertEqual(live_main_pids(current), [])
            environ.return_value = b"SENIOR_STARTUP_RUN=old\0"
            self.assertEqual(live_main_pids(current), [4472])
            environ.reset_mock()
            session.return_value = 12
            self.assertEqual(live_main_pids(current), [])
            environ.assert_not_called()

    def test_first_valid_inputs_release_in_order(self):
        from minimal_vehicle.startup import Startup

        gate = Startup("current", 100)
        for name in ("wheel", "imu", "installation", "raw"):
            gate.observe(name, 99)
        self.assertFalse(gate.raw_ready)
        gate.observe("raw", 101, valid=False)
        for name in ("wheel", "imu", "installation"):
            gate.observe(name, 101)
        self.assertTrue(gate.chassis_ready)
        self.assertFalse(gate.raw_ready)
        gate.observe("raw", 101)
        self.assertTrue(gate.raw_ready)
        self.assertFalse(gate.fusion.is_set())
        for name in ("fused_odom", "fused_tf", "compensated"):
            gate.observe(name, 102)
        self.assertTrue(gate.fusion.is_set())

    def test_missing_lidar_keeps_management_and_stop_available(self):
        spec = importlib.util.spec_from_file_location("supervise", DEPLOY / "vehicle-supervise.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.assertTrue(module.stage_ready("agent", {}, "run"))
        self.assertFalse(module.stage_ready("localization", {"run_id": "run", "inputs": []}, "run"))
        self.assertFalse(
            module.stage_ready(
                "lidar", {"run_id": "old", "inputs": ["wheel", "imu", "installation"]}, "run"
            )
        )

    def test_direct_lidar_parameters_match_launch(self):
        spec = importlib.util.spec_from_file_location("supervise", DEPLOY / "vehicle-supervise.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        command = module.lidar_command(Path("/selected overlay"), "/dev/custom")
        self.assertIn("serial_port:=/dev/custom", command)
        self.assertIn("/selected overlay/live-n10plus.yaml", command)
        self.assertIn("__ns:=/x10", command)
        self.assertIn("__node:=lslidar_driver_node", command)
        self.assertNotIn("launch", command)

    def test_preflight_release_is_deferred_and_idempotent(self):
        import asyncio
        from unittest.mock import patch

        from minimal_vehicle.nav2 import Nav2Action

        async def check():
            with patch("minimal_vehicle.nav2.navigation_preflight", return_value=None) as preflight:
                action = Nav2Action(
                    None, None, None, dimensions=None, overlay=None, defer_preflight=True
                )
                self.assertIsNone(action.check_task)
                action.initial_matching_complete()
                first = action.check_task
                action.initial_matching_complete()
                self.assertIs(action.check_task, first)
                await first
                preflight.assert_called_once()
                self.assertIsNone(action.block_reason)

        asyncio.run(check())


class StartupObserverTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        modules = {}
        for name, types in {
            "lslidar_msgs.msg": ("CompensatedSweep", "TimedSweep"),
            "nav_msgs.msg": ("Odometry",),
            "sensor_msgs.msg": ("Imu",),
            "tf2_msgs.msg": ("TFMessage",),
        }.items():
            modules[name] = ModuleType(name)
            for kind in types:
                setattr(modules[name], kind, type(kind, (), {}))
        qos = ModuleType("rclpy.qos")
        qos.DurabilityPolicy = NS(TRANSIENT_LOCAL=1)
        qos.QoSProfile = lambda **options: options
        qos.qos_profile_sensor_data = object()
        modules["rclpy.qos"] = qos
        self.addCleanup(patch.stopall)
        patch.dict(sys.modules, modules).start()
        patch.dict(
            os.environ,
            {
                "SENIOR_STARTUP_RUN": "run",
                "SENIOR_STARTUP_TIME": "100",
                "SENIOR_STARTUP_RECEIPT": str(Path(self.temp.name) / "ready.json"),
            },
        ).start()
        self.callbacks = {}
        self.destroyed = []

        def subscribe(kind, topic, callback, qos):
            self.callbacks[topic] = callback
            return topic

        def destroy(topic):
            self.assertNotIn(topic, self.destroyed)
            self.destroyed.append(topic)

        self.node = NS(create_subscription=subscribe, destroy_subscription=destroy)
        from minimal_vehicle.startup_ros import StartupObserver

        self.observer = StartupObserver(self.node, {})
        self.addCleanup(self.observer.close)

    def tf(self, parent, child, *, valid=True):
        return NS(
            header=NS(frame_id=parent, stamp=NS(sec=0, nanosec=0)),
            child_frame_id=child,
            transform=NS(
                translation=NS(x=0.0, y=0.0, z=0.0),
                rotation=NS(x=0.0, y=0.0, z=0.0, w=1.0 if valid else 0.0),
            ),
        )

    def raw(self, source="reconnected", end=102):
        return NS(
            source=source,
            frame_id="laser",
            circle=1,
            projection_bins=1000,
            end_time=end,
            beams=[
                NS(
                    time=end - 0.01,
                    received_at=end,
                    angle=0.0,
                    time_uncertainty=0.0,
                    state=1,
                    raw_mm=1000,
                )
            ],
        )

    def test_static_chain_accepts_zero_stamps_and_releases_subscription(self):
        callback = self.callbacks["/tf_static"]
        callback(NS(transforms=[self.tf("base_footprint", "mount")]))
        self.assertNotIn("installation", self.observer.gate.inputs)
        callback(NS(transforms=[self.tf("mount", "laser", valid=False)]))
        self.assertNotIn("installation", self.observer.gate.inputs)
        callback(NS(transforms=[self.tf("mount", "laser")]))
        self.assertIn("installation", self.observer.gate.inputs)
        self.assertIn("/tf_static", self.destroyed)

    def test_each_input_releases_and_close_is_idempotent(self):
        wheel = NS(
            header=NS(stamp=NS(sec=101, nanosec=0)),
            child_frame_id="base_footprint",
            twist=NS(twist=NS(linear=NS(x=0.0, y=0.0), angular=NS(z=0.0))),
        )
        self.callbacks["/odom"](wheel)
        self.assertIn("/odom", self.destroyed)
        self.callbacks["/lidar/timed_sweep"](self.raw())
        self.assertIn("/lidar/timed_sweep", self.destroyed)
        self.callbacks["/lidar/timed_sweep"](self.raw("late-callback"))
        self.assertEqual(self.destroyed.count("/lidar/timed_sweep"), 1)
        self.observer.close()
        self.observer.close()
        self.assertEqual(set(self.destroyed), set(self.callbacks))
        # Already queued callbacks cannot change the closed observer.
        before = self.observer.gate.snapshot()
        self.callbacks["/tf_static"](NS(transforms=[self.tf("base_footprint", "laser")]))
        self.assertEqual(before, self.observer.gate.snapshot())

    def test_lidar_installation_composes_static_chain_before_xy_projection(self):
        spec = importlib.util.spec_from_file_location("supervise", DEPLOY / "vehicle-supervise.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        # The common parent is rotated 90 degrees from the chassis. A pitched
        # intermediate frame turns the vertical offset into a horizontal one.
        base = self.tf("root", "base_footprint")
        base.transform.rotation.z = base.transform.rotation.w = 0.5**0.5
        base.transform.translation.y = 0.1
        mount = self.tf("root", "mount")
        mount.transform.rotation.y = mount.transform.rotation.w = 0.5**0.5
        laser = self.tf("mount", "laser")
        laser.transform.translation.z = 0.2
        laser.transform.rotation.x, laser.transform.rotation.w = 1.0, 0.0
        callback = self.callbacks["/tf_static"]
        callback(NS(transforms=[base, laser]))
        self.assertNotIn("installation", self.observer.gate.inputs)
        callback(NS(transforms=[mount]))
        receipt = json.loads(self.observer.path.read_text())
        projection = receipt["body_from_lidar_xy"]
        for actual, expected in zip(projection, [-0.1, -0.2, 0, -1, 0, 0], strict=True):
            self.assertAlmostEqual(actual, expected)
        dimensions = {"length_m": 0.6, "width_m": 0.5}
        args = module.body_filter_args(dimensions, receipt)
        self.assertIn('body_filter_frame:="laser"', args)
        values = json.loads(
            next(arg.split(":=")[1] for arg in args if arg.startswith("body_filter:="))
        )
        self.assertEqual(values, [0.6, 0.5, *projection])
        with patch("sys.stderr") as errors:
            for invalid in (None, {}, {"length_m": 0.6, "width_m": 0}):
                self.assertEqual(module.body_filter_args(invalid, receipt), [])
            self.assertEqual(module.body_filter_args(dimensions, {}), [])
            self.assertEqual(module.body_filter_args(dimensions, {**receipt, "frames": None}), [])
            self.assertIn("vehicle_dimensions missing", str(errors.write.call_args_list))

    def test_cyclic_installation_cannot_supply_an_identity_fallback(self):
        callback = self.callbacks["/tf_static"]
        callback(NS(transforms=[self.tf("laser", "mount"), self.tf("mount", "laser")]))
        self.assertNotIn("installation", self.observer.gate.inputs)
        self.assertIsNone(json.loads(self.observer.path.read_text())["body_from_lidar_xy"])
        laser = self.tf("base_footprint", "laser")
        laser.transform.translation.x = 0.15699
        laser.transform.translation.y = 0.00201
        callback(NS(transforms=[laser]))
        receipt = json.loads(self.observer.path.read_text())
        self.assertEqual(receipt["body_from_lidar_xy"], [0.15699, 0.00201, 1, 0, 0, 1])

    def test_occluded_circle_releases_raw_only(self):
        raw = self.raw()
        raw.beams[0].state = 0  # Unknown still carries its original range.
        self.callbacks["/lidar/timed_sweep"](raw)
        self.assertIn("raw", self.observer.gate.inputs)
        message = NS(
            raw=raw,
            header=NS(frame_id="base_footprint", stamp=NS(sec=102, nanosec=0)),
            beams=[NS(geometry_valid=False, state=0)],
            prediction_source="current-predictor",
        )
        self.callbacks["/lidar/compensated_sweep"](message)
        self.assertNotIn("compensated", self.observer.gate.inputs)
        self.assertFalse(self.observer.gate.fusion.is_set())
        self.assertNotIn("/lidar/compensated_sweep", self.destroyed)

    def test_reconnected_source_can_finish_without_raw_subscription(self):
        self.callbacks["/lidar/timed_sweep"](self.raw("first"))
        raw = self.raw("after-reenumeration", end=103)
        beam = NS(
            geometry_valid=True,
            state=1,
            origin_x=0.0,
            origin_y=0.0,
            origin_yaw=0.0,
            endpoint_x=1.0,
            endpoint_y=0.0,
            position_uncertainty=0.0,
            yaw_uncertainty=0.0,
        )
        message = NS(
            raw=raw,
            header=NS(frame_id="base_footprint", stamp=NS(sec=103, nanosec=0)),
            beams=[beam],
            prediction_source="current-predictor",
        )
        raw.end_time = 99
        self.callbacks["/lidar/compensated_sweep"](message)
        self.assertNotIn("compensated", self.observer.gate.inputs)
        raw.end_time = 103
        beam.geometry_valid = False
        self.callbacks["/lidar/compensated_sweep"](message)
        self.assertNotIn("compensated", self.observer.gate.inputs)
        beam.geometry_valid = True
        self.callbacks["/lidar/compensated_sweep"](message)
        self.assertIn("compensated", self.observer.gate.inputs)
        self.assertIn("/lidar/compensated_sweep", self.destroyed)

    def test_invalid_data_keeps_waiting_with_diagnostics_then_recovers(self):
        raw = self.raw(end=99)
        self.callbacks["/lidar/timed_sweep"](raw)
        self.assertNotIn("raw", self.observer.gate.inputs)
        raw = self.raw()
        raw.beams[0].time = float("nan")
        self.callbacks["/lidar/timed_sweep"](raw)
        receipt = json.loads(self.observer.path.read_text())
        self.assertIn("raw", receipt["missing"])
        self.assertIn("raw", receipt["rejected"])
        self.callbacks["/lidar/timed_sweep"](self.raw())
        self.assertIn("raw", self.observer.gate.inputs)

    def test_all_ready_releases_every_probe(self):
        self.test_reconnected_source_can_finish_without_raw_subscription()
        wheel = NS(
            header=NS(frame_id="odom_combined", stamp=NS(sec=104, nanosec=0)),
            child_frame_id="base_footprint",
            twist=NS(twist=NS(linear=NS(x=0.0, y=0.0), angular=NS(z=0.0))),
        )
        self.callbacks["/odom"](wheel)
        self.callbacks["/odom_combined"](wheel)
        imu = NS(
            header=wheel.header,
            angular_velocity=NS(x=0.0, y=0.0, z=0.0),
            linear_acceleration=NS(x=0.0, y=0.0, z=9.8),
        )
        self.callbacks["/imu/data_raw"](imu)
        self.callbacks["/tf_static"](NS(transforms=[self.tf("base_footprint", "laser")]))
        fused = self.tf("odom_combined", "base_footprint")
        fused.header.stamp.sec = 104
        self.callbacks["/tf"](NS(transforms=[fused]))
        self.assertTrue(self.observer.gate.fusion.is_set())
        self.assertTrue(self.observer.closed)
        self.assertEqual(self.observer.subscriptions, {})
        self.assertEqual(set(self.destroyed), set(self.callbacks))
        self.assertEqual(json.loads(self.observer.path.read_text())["missing"], [])

    def test_driver_parameters_determine_sensor_frame(self):
        from minimal_vehicle.startup_ros import lidar_frame

        path = Path(self.temp.name) / "live-n10plus.yaml"
        path.write_text(
            "x10:\n  lslidar_driver_node:\n    ros__parameters:\n      frame_id: roof_laser\n"
        )
        with patch.dict(os.environ, {"SENIOR_STARTUP_LIDAR_PARAMETERS": str(path)}):
            self.assertEqual(lidar_frame({"lidar_frame": "ignored"}), "roof_laser")


HELPER = """import json, os, signal, subprocess, sys, time
from pathlib import Path
root = Path(os.environ["TEST_ROOT"])
name = Path(sys.argv[0]).name
if name == "vehicle_telemetry_node":
    role = "telemetry"
elif name == "astra_camera_node":
    role = "camera"
elif name == "agent.py":
    role = "agent"
else:
    role = "lidar" if "lslidar_driver" in sys.argv else "chassis"
from importlib.metadata import version
assert version("ros2cli") == "0.0.1"
import ros2cli, vendor_probe
assert ros2cli.SOURCE == "ros-underlay" and vendor_probe.SOURCE == "vendor-underlay"
if os.environ.get("TEST_VERSIONED_IMPORTS"):
    import project_probe, contract_probe, manager_probe
    assert (project_probe.SOURCE, contract_probe.SOURCE, manager_probe.SOURCE) == (
        "versioned-project", "versioned-contracts", "versioned-manager")
def record(event):
    with (root / "events").open("a") as f:
        f.write(json.dumps({"role": role, "event": event, "pid": os.getpid(),
            "token": os.environ.get("SENIOR_VEHICLE_TOKEN"),
            "retired_token": os.environ.get("MINIMAL_VEHICLE_TOKEN"),
            "domain": os.environ.get("ROS_DOMAIN_ID"), "argv": sys.argv,
            "overlay": os.environ.get("TEST_OVERLAY"),
            "pythonpath": os.environ.get("PYTHONPATH"),
            "setup_input": os.environ.get("TEST_SETUP_INPUT"),
            "ros2cli": ros2cli.__file__, "vendor": vendor_probe.__file__,
            "ros2cli_version": version("ros2cli"),
            "python": sys.executable, "tmpdir": os.environ.get("TMPDIR"),
            "ros_home": os.environ.get("ROS_HOME"),
            "ros_log": os.environ.get("ROS_LOG_DIR")}) + "\\n")
def stop(*_):
    record("stopped")
    sys.exit(0)
signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, signal.SIG_IGN if role == "camera"
              and os.environ.get("TEST_SLOW_CAMERA") else stop)
record("started")
if role == "camera" and os.environ.get("TEST_CAMERA_DEVICE"):
    if not (root / "device-connected").exists():
        record("device-missing")
        sys.exit(7)
if role == "agent":
    receipt = Path(os.environ["SENIOR_STARTUP_RECEIPT"])
    pending = receipt.with_suffix(".pending")
    inputs = ["wheel", "imu", "installation"]
    if not os.environ.get("TEST_NO_RAW"):
        inputs.append("raw")
    pending.write_text(json.dumps({"run_id": os.environ["SENIOR_STARTUP_RUN"], "inputs": inputs}))
    pending.replace(receipt)
if role == "lidar" and os.environ.get("TEST_LEADER_EXIT"):
    subprocess.Popen([sys.executable, "-c", "import signal,time; "
        "signal.signal(signal.SIGINT, signal.SIG_IGN); time.sleep(120)"])
    time.sleep(.3)
    sys.exit(0)
if role == os.environ.get("TEST_FAIL_ROLE"):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        rows = [json.loads(line) for line in (root / "events").read_text().splitlines()]
        if len({row["role"] for row in rows if row["event"] == "started"}) == 4:
            break
        time.sleep(.02)
    time.sleep(.3)
    sys.exit(7)
while True:
    time.sleep(.05)
"""


def wait_until(check, timeout=15):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        result = check()
        if result:
            return result
        time.sleep(0.03)
    raise AssertionError("timed out waiting for isolated runtime")


class RuntimeIntegrationTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="minimal-runtime-")
        self.root = Path(self.temp.name).resolve()
        self.live = self.root / "live with spaces"
        self.live.mkdir(mode=0o700)
        executable = self.live / "native-install/libexec/minimal_vehicle/vehicle_telemetry_node"
        executable.parent.mkdir(parents=True)
        executable.write_text(f"#!{Path(sys._base_executable).resolve()}\n" + HELPER)
        executable.chmod(0o700)
        self.control = self.live
        credentials = self.control / "device.json"
        credentials.write_text(json.dumps({"robot_id": "test", "device_token": "secret-test"}))
        credentials.chmod(0o600)
        (self.control / "config.json").write_text('{"ros_domain": 183, "robot_id": "test"}')
        (self.live / "maps").mkdir()
        (self.live / "maps/sentinel").write_text("production-data")
        package = self.live / "minimal_vehicle"
        package.mkdir()
        (package / "__init__.py").touch()
        (package / "agent.py").write_text(HELPER)
        (package / "chassis.py").write_text(HELPER)
        self.overlay = self.live / "installed-overlay"
        self.overlay.mkdir()
        self.lidar_binary = self.overlay / "lib/lslidar_driver/lslidar_driver_node"
        self.lidar_binary.parent.mkdir(parents=True)
        self.lidar_binary.write_text(
            f"#!{Path(sys._base_executable).resolve()}\n"
            + HELPER.replace(
                '"lidar" if "lslidar_driver" in sys.argv else "chassis"',
                '"lidar" if "lslidar_driver_node" in sys.argv[0] else "chassis"',
            )
        )
        self.lidar_binary.chmod(0o700)
        self.overlay_python = self.overlay / "python"
        self.overlay_python.mkdir()
        (self.overlay / "live-n10plus.yaml").write_text("existing parameters")
        (self.overlay / "local_setup.bash").write_text(
            "export TEST_OVERLAY=selected\n"
            'export PYTHONPATH="$TEST_ROOT/live with spaces/installed-overlay/python'
            '${PYTHONPATH:+:$PYTHONPATH}"\n'
        )
        self.ros_python = self.root / "ros-python"
        self.ros_python.mkdir()
        (self.ros_python / "ros2cli.py").write_text('SOURCE = "ros-underlay"\n')
        metadata = self.ros_python / "ros2cli-0.0.1.dist-info"
        metadata.mkdir()
        (metadata / "METADATA").write_text("Metadata-Version: 2.1\nName: ros2cli\nVersion: 0.0.1\n")
        self.vendor_python = self.root / "vendor-python"
        self.vendor_python.mkdir()
        (self.vendor_python / "vendor_probe.py").write_text('SOURCE = "vendor-underlay"\n')
        setup = self.root / "setup.bash"
        setup.write_text(
            'export TEST_SETUP_INPUT="${PYTHONPATH:-}"\n'
            'export PYTHONPATH="$TEST_ROOT/ros-python${PYTHONPATH:+:$PYTHONPATH}"\n'
        )
        self.vendor_setup = self.root / "vendor-setup.bash"
        self.vendor_setup.write_text(
            'export PYTHONPATH="$TEST_ROOT/vendor-python${PYTHONPATH:+:$PYTHONPATH}"\n'
        )
        executable = self.root / "ros2"
        executable.write_text(f"#!{Path(sys._base_executable).resolve()}\n" + HELPER)
        executable.chmod(0o700)
        self.env = dict(os.environ)
        self.env.update(
            PATH=str(self.root) + os.pathsep + self.env.get("PATH", ""),
            TEST_ROOT=str(self.root),
            SENIOR_VEHICLE_TOKEN="must-not-leak-to-hardware",
            MINIMAL_VEHICLE_TOKEN="retired-secret-must-not-leak",
        )
        self.process = None
        self.output = (self.root / "output").open("w+")

    def tearDown(self):
        if self.process is not None and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=35)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        # Test cleanup only: never touch a PID/group not recorded by these helpers.
        for row in self.events():
            if row["event"] == "started":
                try:
                    os.killpg(row["pid"], signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self.output.close()
        self.temp.cleanup()

    def events(self):
        path = self.root / "events"
        return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []

    def start(self, **extra):
        self.env.update(extra)
        self.assertTrue((DEPLOY / "vehicle-runtime.sh").is_file(), "formal runtime is missing")
        self.process = subprocess.Popen(
            [
                "bash",
                str(DEPLOY / "vehicle-runtime.sh"),
                "run",
                "--config",
                str(self.control / "config.json"),
                "--credentials",
                str(self.control / "device.json"),
                "--ros-domain",
                "183",
                "--lidar-overlay",
                str(self.overlay),
                "--python",
                sys.executable,
                "--project-dir",
                str(self.live),
                "--ros-setup",
                str(self.root / "setup.bash"),
                "--vendor-setup",
                str(self.vendor_setup),
            ],
            env=self.env,
            stdout=self.output,
            stderr=subprocess.STDOUT,
        )

    def stop(self):
        return subprocess.run(
            [
                sys.executable,
                str(DEPLOY / "vehicle-supervise.py"),
                "stop",
                "--live-dir",
                str(self.live),
            ],
            capture_output=True,
            text=True,
            timeout=35,
        )

    def state(self, name):
        return json.loads((self.live / ".runtime" / name).read_text())

    def assert_no_stop_receipt(self):
        self.assertFalse((self.live / ".runtime/stopped.json").exists())

    def prepare_camera(self):
        from shutil import copyfile

        asset = Path("ros2/src/senior_robot/config/astra_capture.yaml")
        params = self.live / asset
        params.parent.mkdir(parents=True)
        copyfile(DEPLOY.parent / asset, params)
        ament = self.overlay_python / "ament_index_python"
        ament.mkdir()
        (ament / "__init__.py").touch()
        (ament / "packages.py").write_text(
            f'def get_package_prefix(name):\n    assert name == "astra_camera"\n'
            f"    return {str(self.overlay)!r}\n"
        )
        binary = self.overlay / "lib/astra_camera/astra_camera_node"
        binary.parent.mkdir(parents=True)
        return binary

    def install_camera(self, binary):
        staged = binary.with_suffix(".staged")
        staged.write_text(f"#!{Path(sys._base_executable).resolve()}\n" + HELPER)
        staged.chmod(0o700)
        staged.replace(binary)

    def started_cameras(self):
        return [
            row for row in self.events() if row["role"] == "camera" and row["event"] == "started"
        ]

    def test_astra_dual_stream_starts_after_core_and_stops(self):
        import yaml

        binary = self.prepare_camera()
        self.install_camera(binary)
        self.start()
        wait_until(lambda: len(self.events()) >= 5)
        started = {row["role"]: row for row in self.events() if row["event"] == "started"}
        self.assertEqual(set(started), {"camera", "agent", "chassis", "lidar", "telemetry"})
        camera = started["camera"]
        wait_until(lambda: len(self.state("current.json")["groups"]) == 5)
        self.assertEqual(
            self.state("current.json")["groups"],
            [started[role]["pid"] for role in ("chassis", "agent", "lidar", "telemetry", "camera")],
        )
        args = camera["argv"]
        self.assertIn("__ns:=/camera", args)
        self.assertIn("__node:=camera", args)
        self.assertIn("enable_color:=true", args)
        self.assertIn("enable_depth:=true", args)
        self.assertIn("enable_ir:=false", args)
        self.assertIn("enable_point_cloud:=false", args)
        self.assertIn("enable_colored_point_cloud:=false", args)
        params = yaml.safe_load(Path(args[args.index("--params-file") + 1]).read_text())
        values = params["/**"]["ros__parameters"]
        self.assertIn("color_camera_info_qos", values)
        self.assertIn("depth_camera_info_qos", values)
        self.assertIsNone(camera["token"])
        self.assertIsNone(camera["retired_token"])
        self.assertEqual(camera["domain"], "183")
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=5), 0)
        self.assert_no_stop_receipt()
        self.assertEqual(
            [
                row["pid"]
                for row in self.events()
                if row["event"] == "stopped" and row["role"] == "camera"
            ],
            [camera["pid"]],
        )

    def test_missing_astra_then_camera_exit_and_slow_stop_keeps_core_independent(self):
        binary = self.prepare_camera()
        self.start(TEST_SLOW_CAMERA="1", TEST_CAMERA_DEVICE="1")
        wait_until(lambda: len(self.events()) >= 4)
        wait_until(lambda: len(self.state("current.json")["groups"]) == 4)
        core = self.state("current.json")["groups"]
        self.assertEqual(len(core), 4)
        self.assertFalse(self.started_cameras())
        self.install_camera(binary)
        wait_until(lambda: any(row["event"] == "device-missing" for row in self.events()))
        (self.root / "device-connected").touch()
        wait_until(lambda: len(self.started_cameras()) == 2)
        first = self.started_cameras()[1]
        os.kill(first["pid"], signal.SIGKILL)
        wait_until(lambda: len(self.started_cameras()) == 3)
        second = self.started_cameras()[2]
        wait_until(lambda: self.state("current.json")["groups"] == [*core, second["pid"]])
        self.assertIsNone(self.process.poll())
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=5), 0)
        stopped = [row["role"] for row in self.events() if row["event"] == "stopped"]
        self.assertLess(stopped.index("agent"), stopped.index("chassis"))
        self.assertLess(stopped.index("chassis"), stopped.index("camera"))
        self.assertEqual(self.state("current.json")["groups"], [*core, second["pid"]])
        self.assert_no_stop_receipt()

    def test_pipeline_credentials_and_ordered_stop(self):
        # Catches a token passed to hardware, wrong launch params, or hardware stopped first.
        self.start()
        rows = wait_until(lambda: self.events() if len(self.events()) >= 4 else None)
        started = {row["role"]: row for row in rows}
        self.assertEqual(set(started), {"agent", "chassis", "lidar", "telemetry"})
        self.assertEqual(started["agent"]["token"], "secret-test")
        self.assertTrue(all(row["retired_token"] is None for row in rows))
        self.assertIsNone(started["lidar"]["token"])
        self.assertIsNone(started["chassis"]["token"])
        self.assertEqual({row["domain"] for row in rows}, {"183"})
        self.assertEqual({row["overlay"] for row in rows}, {"selected"})
        self.assertEqual({row["tmpdir"] for row in rows}, {str(self.control / ".tmp")})
        self.assertEqual({row["ros_home"] for row in rows}, {str(self.control / "ros-home")})
        self.assertEqual({row["ros_log"] for row in rows}, {str(self.control / "ros-log")})
        self.assert_sdk_paths(rows, self.live)
        self.assertIn(str(self.overlay / "live-n10plus.yaml"), started["lidar"]["argv"])
        self.assertEqual(Path(started["chassis"]["argv"][0]).name, "chassis.py")
        self.assertNotIn("--calibrated-imu", started["chassis"]["argv"])
        self.assertIn("--config", started["chassis"]["argv"])
        self.assertIn(str(self.control / "config.json"), started["chassis"]["argv"])
        current = self.state("current.json")
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=5), 0)
        stopped = [row["role"] for row in self.events() if row["event"] == "stopped"]
        self.assertEqual(stopped[0], "agent")
        self.assertEqual(set(stopped), {"agent", "lidar", "chassis", "telemetry"})
        self.assertEqual(self.state("request.json"), {"run_id": current["run_id"]})
        self.assert_no_stop_receipt()
        self.assertEqual((self.live / "maps/sentinel").read_text(), "production-data")

    def test_missing_raw_lidar_keeps_agent_running_and_can_stop(self):
        self.start(TEST_NO_RAW="1")
        wait_until(lambda: len(self.events()) >= 3)
        self.assertEqual({row["role"] for row in self.events()}, {"chassis", "agent", "lidar"})
        self.assertIsNone(self.process.poll())
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=5), 0)
        stopped = [row["role"] for row in self.events() if row["event"] == "stopped"]
        self.assertEqual(stopped[0], "agent")
        self.assertEqual(stopped[-1], "chassis")
        self.assert_no_stop_receipt()

    def test_single_localization_is_required_and_reclaimed_without_mapping(self):
        config_path = self.control / "config.json"
        config = json.loads(config_path.read_text())
        config["scan_topic"] = "/scan"
        config_path.write_text(json.dumps(config))
        self.start()
        rows = wait_until(lambda: self.events() if len(self.events()) >= 4 else None)
        telemetry = next(row for row in rows if row["role"] == "telemetry")
        self.assertIsNone(telemetry["token"])
        self.assertEqual(telemetry["overlay"], "selected")
        self.assertEqual(sum(row["role"] == "telemetry" for row in rows), 1)
        self.assertIn("wheel_topic:=/odom", telemetry["argv"])
        timed_input = "timed_sweep_topic:=/lidar/timed_sweep"
        self.assertIn(timed_input, telemetry["argv"])
        self.assertEqual(sum(row["argv"].count(timed_input) for row in rows), 1)
        self.assertFalse(any(arg.startswith("scan_topic:=") for arg in telemetry["argv"]))
        # Drive still receives the original LaserScan topic through the agent's config.
        agent = next(row for row in rows if row["role"] == "agent")
        agent_config = Path(agent["argv"][agent["argv"].index("--config") + 1])
        self.assertEqual(json.loads(agent_config.read_text())["scan_topic"], "/scan")
        self.assertIn("raw_imu_topic:=/imu/data_raw", telemetry["argv"])
        self.assert_sdk_paths(rows, self.live)
        self.assertEqual(len(self.state("current.json")["groups"]), 4)
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=5), 0)
        stopped = [row["role"] for row in self.events() if row["event"] == "stopped"]
        self.assertEqual(stopped[0], "agent")
        self.assertEqual(set(stopped), {"agent", "telemetry", "lidar", "chassis"})

    def test_localization_exit_stops_existing_control(self):
        self.start(TEST_FAIL_ROLE="telemetry")
        self.assertNotEqual(self.process.wait(timeout=30), 0)
        stopped = {row["role"] for row in self.events() if row["event"] == "stopped"}
        self.assertEqual(stopped, {"agent", "lidar", "chassis"})

    def test_fused_topic_cannot_feed_wheel_input(self):
        path = self.control / "config.json"
        config = json.loads(path.read_text())
        config["odom_topic"] = "/odom_combined"
        path.write_text(json.dumps(config))
        self.start()
        self.assertNotEqual(self.process.wait(timeout=10), 0)
        self.assertEqual(self.events(), [])

    def test_missing_localization_prevents_start(self):
        (self.live / "native-install").rename(self.live / "missing")
        self.start()
        self.assertNotEqual(self.process.wait(timeout=10), 0)
        self.assertEqual(self.events(), [])

    def test_versioned_entry_separates_code_config_credentials_and_domain(self):
        project = self.root / "versioned project"
        project.mkdir()
        (self.live / "native-install").rename(project / "native-install")
        (self.live / "minimal_vehicle").rename(project / "minimal_vehicle")
        self.configure_versioned_imports(project)
        config = self.control / "config.json"
        identity = self.control / "device.json"
        before = {
            path: path.read_bytes() for path in (config, identity, self.live / "maps/sentinel")
        }
        setup = self.root / "setup.bash"
        self.process = subprocess.Popen(
            [
                "bash",
                str(DEPLOY / "vehicle-runtime.sh"),
                "run",
                "--config",
                str(config),
                "--credentials",
                str(identity),
                "--ros-domain",
                "191",
                "--lidar-overlay",
                str(self.overlay),
                "--project-dir",
                str(project),
                "--python",
                sys.executable,
                "--ros-setup",
                str(setup),
                "--vendor-setup",
                str(self.vendor_setup),
            ],
            env=self.env,
            cwd=self.live,
            stdout=self.output,
            stderr=subprocess.STDOUT,
        )
        wait_until(lambda: self.process.poll() is not None or len(self.events()) >= 4)
        self.output.seek(0)
        self.assertIsNone(self.process.poll(), self.output.read())
        started = [row for row in self.events() if row["event"] == "started"]
        self.assertTrue(all(row["domain"] == "191" for row in started))
        self.assert_sdk_paths(started, project)
        self.assertTrue(all(row["token"] is None for row in started if row["role"] != "agent"))
        agent = next(row for row in started if row["role"] == "agent")
        self.assertEqual(agent["token"], "secret-test")
        self.assertIn(str(config), agent["argv"])
        chassis = next(row for row in started if row["role"] == "chassis")
        self.assertIn(str(config), chassis["argv"])
        self.assertEqual(Path(chassis["argv"][0]).parent, project / "minimal_vehicle")
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=10), 0)
        self.assertEqual(before, {path: path.read_bytes() for path in before})
        self.output.seek(0)
        self.assertNotIn("secret-test", self.output.read())

    def configure_versioned_imports(self, project):
        inherited = self.root / "inherited-python"
        inherited.mkdir()
        self.env["PYTHONPATH"] = str(inherited)
        self.env["TEST_VERSIONED_IMPORTS"] = "1"
        (inherited / "ros2cli.py").write_text('raise RuntimeError("inherited ROS source")\n')
        for directory in (inherited, self.live):
            package = directory / "minimal_vehicle"
            package.mkdir(exist_ok=True)
            (package / "__init__.py").touch()
            (package / "agent.py").write_text('raise RuntimeError("old project source")\n')
            (package / "chassis.py").write_text('raise RuntimeError("old project source")\n')
        for relative, module, source in (
            (".", "project_probe", "versioned-project"),
            ("contracts/src", "contract_probe", "versioned-contracts"),
            ("senior_control/src", "manager_probe", "versioned-manager"),
        ):
            directory = project / relative
            directory.mkdir(parents=True, exist_ok=True)
            (directory / (module + ".py")).write_text(f'SOURCE = "{source}"\n')
            (self.vendor_python / (module + ".py")).write_text('SOURCE = "wrong-underlay"\n')

    def assert_sdk_paths(self, rows, project):
        roots = [str(project), str(project / "contracts/src"), str(project / "senior_control/src")]
        for row in rows:
            paths = row["pythonpath"].split(os.pathsep)
            prefix = [str(self.overlay_python)] if row["role"] == "lidar" else []
            self.assertEqual(
                paths,
                prefix
                + roots
                + [str(self.overlay_python), str(self.vendor_python), str(self.ros_python)],
            )
            self.assertEqual(row["ros2cli_version"], "0.0.1")
            self.assertEqual(row["setup_input"], "")
            self.assertEqual(Path(row["ros2cli"]), self.ros_python / "ros2cli.py")
            self.assertEqual(Path(row["vendor"]), self.vendor_python / "vendor_probe.py")
            python = sys._base_executable if row["role"] == "lidar" else sys.executable
            self.assertEqual(Path(row["python"]).resolve(), Path(python).resolve())

    def test_versioned_environment_check_loads_overlay_without_starting_runtime(self):
        project = self.root / "check-code"
        project.mkdir()
        (self.live / "native-install").rename(project / "native-install")
        ldd = self.root / "ldd"
        ldd.write_text("#!/bin/sh\nexit 0\n")
        ldd.chmod(0o700)
        self.env["PATH"] = str(self.root) + os.pathsep + self.env["PATH"]
        for package in (
            "minimal_vehicle",
            "sensor_msgs",
            "nav_msgs",
            "geometry_msgs",
            "std_msgs",
            "ament_index_python",
        ):
            directory = project / package
            directory.mkdir()
            (directory / "__init__.py").write_text("")
        (project / "minimal_vehicle/agent.py").write_text("")
        for package in ("sensor_msgs", "nav_msgs", "geometry_msgs", "std_msgs"):
            (project / package / "msg.py").write_text("")
        (project / "rclpy.py").write_text("")
        (project / "tf2_ros.py").write_text(
            "import os\nfrom pathlib import Path\n"
            "Path(os.environ['TEST_ROOT'], 'mapping-checked').touch()\n"
        )
        # Migration validates the proposed mapping deps before replacing the old config.
        self.env["SENIOR_VEHICLE_MAPPING"] = "1"
        self.configure_versioned_imports(project)
        contracts = project / "contracts/src/senior_contracts"
        contracts.mkdir()
        (contracts / "__init__.py").touch()
        (contracts / "snapshot.py").write_text("class VehicleDimensions: pass\n")
        (project / "minimal_vehicle/nav2.py").write_text(
            "import os\nfrom pathlib import Path\n"
            "def navigation_preflight(config, dimensions, overlay):\n"
            "    assert dimensions is None and config.odom_frame is None\n"
            "    assert str(overlay) == os.environ['EXPECTED_OVERLAY']\n"
            "    Path(os.environ['TEST_ROOT'], 'navigation-checked').touch()\n"
            "    return 'vehicle_dimensions_missing'\n"
        )
        for module in ("project_probe", "contract_probe", "manager_probe"):
            (self.overlay_python / (module + ".py")).write_text('SOURCE = "wrong-overlay"\n')
        (project / "ament_index_python/packages.py").write_text(
            "import os, ros2cli, vendor_probe, project_probe, contract_probe, manager_probe\n"
            "from importlib.metadata import version\n"
            "assert os.environ['TEST_SETUP_INPUT'] == ''\n"
            "assert version('ros2cli') == '0.0.1'\n"
            "assert ros2cli.SOURCE == 'ros-underlay' and vendor_probe.SOURCE == 'vendor-underlay'\n"
            "assert (project_probe.SOURCE, contract_probe.SOURCE, manager_probe.SOURCE) == (\n"
            "    'versioned-project', 'versioned-contracts', 'versioned-manager')\n"
            "def get_package_prefix(name):\n"
            "    if name.startswith('lslidar_') or name == 'turn_on_wheeltec_robot':\n"
            "        return os.environ['EXPECTED_OVERLAY']\n"
            "    return '/vendor'\n"
        )
        chassis = self.overlay_python / "turn_on_wheeltec_robot"
        chassis.mkdir()
        (chassis / "__init__.py").write_text("")
        (chassis / "msg.py").write_text("class ImuCalibration: pass\n")
        binary = self.overlay / "lib/turn_on_wheeltec_robot/wheeltec_robot_node"
        binary.parent.mkdir(parents=True)
        binary.touch()
        self.env["EXPECTED_OVERLAY"] = str(self.overlay)
        config, identity = self.control / "config.json", self.control / "device.json"
        before = {
            path: path.read_bytes() for path in (config, identity, self.live / "maps/sentinel")
        }
        setup = self.root / "setup.bash"
        result = subprocess.run(
            [
                "bash",
                str(DEPLOY / "vehicle-runtime.sh"),
                "check",
                "--config",
                str(config),
                "--credentials",
                str(identity),
                "--ros-domain",
                "191",
                "--lidar-overlay",
                str(self.overlay),
                "--project-dir",
                str(project),
                "--python",
                sys.executable,
                "--ros-setup",
                str(setup),
                "--vendor-setup",
                str(self.vendor_setup),
            ],
            env=self.env,
            cwd=self.live,
            capture_output=True,
            text=True,
            timeout=10,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue((self.root / "navigation-checked").is_file())
        self.assertIn("navigation unavailable: vehicle_dimensions_missing", result.stderr)
        self.assertTrue((self.root / "mapping-checked").is_file())
        self.assertFalse((self.live / ".runtime").exists())
        self.assertFalse(self.events())
        self.assertEqual(before, {path: path.read_bytes() for path in before})

    def test_early_exit_cleans_groups_and_leaves_old_receipt_untouched(self):
        runtime = self.live / ".runtime"
        runtime.mkdir(mode=0o700)
        receipt = runtime / "stopped.json"
        receipt.write_text('{"run_id":"old", "groups_exited":true}')
        before = receipt.read_bytes(), receipt.stat().st_mtime_ns
        self.start(TEST_FAIL_ROLE="chassis")
        self.assertNotEqual(self.process.wait(timeout=30), 0)
        current = self.state("current.json")
        self.assertNotEqual(current["run_id"], "old")
        self.assertEqual((receipt.read_bytes(), receipt.stat().st_mtime_ns), before)
        stopped = {row["role"] for row in self.events() if row["event"] == "stopped"}
        self.assertTrue({"agent", "lidar"}.issubset(stopped))

    def test_exited_launch_leader_does_not_hide_live_group(self):
        # wait(leader) alone would leave the sleeping grandchild behind.
        self.start(TEST_LEADER_EXIT="1")
        self.assertNotEqual(self.process.wait(timeout=30), 0)
        self.assert_no_stop_receipt()
        leader = next(row["pid"] for row in self.events() if row["role"] == "lidar")
        if sys.platform == "linux":
            for entry in Path("/proc").iterdir():
                if entry.name.isdigit():
                    try:
                        fields = (entry / "stat").read_text().rsplit(")", 1)[1].split()
                    except FileNotFoundError:
                        continue
                    self.assertFalse(int(fields[2]) == leader and fields[0] != "Z")
        else:
            result = subprocess.run(
                ["ps", "-axo", "pgid=,stat="], capture_output=True, text=True, check=True
            )
            self.assertFalse(
                any(
                    int(row.split()[0]) == leader and not row.split()[1].startswith("Z")
                    for row in result.stdout.splitlines()
                )
            )

    def test_insecure_credentials_fail_before_hardware(self):
        (self.control / "device.json").chmod(0o644)
        self.start()
        self.assertNotEqual(self.process.wait(timeout=5), 0)
        self.assertEqual(self.events(), [])

    def test_live_main_processes_block_replacement_after_supervisor_is_killed(self):
        # Killing only the supervisor must never permit a replacement over live hardware.
        self.start()
        wait_until(lambda: len(self.events()) >= 4)
        previous = self.state("current.json")
        self.process.kill()
        self.process.wait(timeout=5)
        runtime = self.live / ".runtime"
        (runtime / "stopped.json").write_text('{"run_id":"old", "groups_exited":true}')
        stop = self.stop()
        self.assertNotEqual(stop.returncode, 0)
        self.start()
        self.assertNotEqual(self.process.wait(timeout=5), 0)
        self.assertEqual(len(self.events()), 4)
        self.assertEqual(self.state("current.json"), previous)

    def test_successful_restart_does_not_accept_previous_stop_request(self):
        self.start()
        wait_until(lambda: len(self.events()) >= 4)
        first = self.state("current.json")["run_id"]
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=5), 0)
        self.start()
        wait_until(lambda: len(self.events()) >= 9)
        self.assertNotEqual(self.state("current.json")["run_id"], first)
        self.assertIsNone(self.process.poll())
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=5), 0)

    def test_restart_from_five_historical_pids_without_stop_receipt(self):
        runtime = self.live / ".runtime"
        runtime.mkdir(mode=0o700)
        (runtime / "owner.lock").touch(mode=0o600)
        groups = []
        for _ in range(5):
            with subprocess.Popen([sys.executable, "-c", "pass"], start_new_session=True) as child:
                groups.append(child.pid)
        (runtime / "current.json").write_text(
            json.dumps({"run_id": "old-run", "groups": groups, "waiting_for": None})
        )
        self.install_camera(self.prepare_camera())
        self.start()
        wait_until(lambda: len(self.events()) == 5 or self.process.poll() is not None)
        self.assertIsNone(self.process.poll())
        self.assertNotEqual(self.state("current.json")["run_id"], "old-run")
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=5), 0)
        self.assert_no_stop_receipt()

    def test_malformed_old_runtime_records_do_not_block_start(self):
        runtime = self.live / ".runtime"
        runtime.mkdir(mode=0o700)
        for name in ("current.json", "ready.json", "request.json"):
            (runtime / name).write_text("incomplete JSON")
        self.start()
        wait_until(lambda: len(self.events()) >= 4 or self.process.poll() is not None)
        self.assertIsNone(self.process.poll())
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=5), 0)
        self.assert_no_stop_receipt()

    def test_reused_pid_does_not_block_start_or_receive_signals(self):
        unrelated = subprocess.Popen(
            [sys.executable, "-c", "import time; time.sleep(60)"],
            env={**self.env, "SENIOR_STARTUP_RUN": "a-different-run"},
            start_new_session=True,
        )
        try:
            runtime = self.live / ".runtime"
            runtime.mkdir(mode=0o700)
            (runtime / "current.json").write_text(
                json.dumps({"run_id": "old-run", "groups": [unrelated.pid]})
            )
            self.start()
            wait_until(lambda: len(self.events()) >= 4 or self.process.poll() is not None)
            self.assertIsNone(self.process.poll())
            self.assertEqual(self.stop().returncode, 0)
            self.assertEqual(self.process.wait(timeout=5), 0)
            self.assertIsNone(unrelated.poll())
        finally:
            unrelated.terminate()
            unrelated.wait(timeout=5)

    def test_orphaned_descendant_fails_stop_but_does_not_block_start(self):
        leader = subprocess.Popen(
            [
                sys.executable,
                "-c",
                "import subprocess, sys; "
                "child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'], "
                "stdout=subprocess.DEVNULL); print(child.pid)",
            ],
            env={**self.env, "SENIOR_STARTUP_RUN": "old-run"},
            start_new_session=True,
            stdout=subprocess.PIPE,
            text=True,
        )
        try:
            output, _ = leader.communicate(timeout=5)
            self.assertEqual(leader.returncode, 0)
            descendant = int(output)
            self.assertEqual(os.getpgid(descendant), leader.pid)
            runtime = self.live / ".runtime"
            runtime.mkdir(mode=0o700)
            (runtime / "current.json").write_text(
                json.dumps({"run_id": "old-run", "groups": [leader.pid]})
            )
            self.assertNotEqual(self.stop().returncode, 0)
            self.start()
            wait_until(lambda: len(self.events()) >= 4 or self.process.poll() is not None)
            self.assertIsNone(self.process.poll())
            self.assertEqual(self.stop().returncode, 0)
            self.assertEqual(self.process.wait(timeout=5), 0)
            self.assertEqual(os.getpgid(descendant), leader.pid)
        finally:
            os.killpg(leader.pid, signal.SIGKILL)
            leader.wait(timeout=5)


if __name__ == "__main__":
    unittest.main()
