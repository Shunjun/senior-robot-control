"""Real isolated process groups; fake only ROS/hardware and the cloud Agent."""

import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

DEPLOY = Path(__file__).resolve().parents[2] / "deploy"

HELPER = """import json, os, signal, subprocess, sys, time
from pathlib import Path
root = Path(os.environ["TEST_ROOT"])
name = Path(sys.argv[0]).name
if name == "vehicle_telemetry_node":
    role = "telemetry"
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
signal.signal(signal.SIGINT, stop)
record("started")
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
        self.assertIn(
            "params_file:=" + str(self.overlay / "live-n10plus.yaml"), started["lidar"]["argv"]
        )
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
        self.assertEqual(self.state("stopped.json")["run_id"], current["run_id"])
        self.assertEqual((self.live / "maps/sentinel").read_text(), "production-data")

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

    def test_early_exit_cleans_groups_and_rejects_stale_receipt(self):
        # A previous receipt must never satisfy this invocation's stop request.
        runtime = self.live / ".runtime"
        runtime.mkdir(mode=0o700)
        (runtime / "stopped.json").write_text('{"run_id":"old", "groups_exited":true}')
        self.start(TEST_FAIL_ROLE="chassis")
        self.assertNotEqual(self.process.wait(timeout=30), 0)
        current = self.state("current.json")
        self.assertNotEqual(current["run_id"], "old")
        self.assertEqual(self.state("stopped.json")["run_id"], current["run_id"])
        self.assertTrue(self.state("stopped.json")["groups_exited"])
        stopped = {row["role"] for row in self.events() if row["event"] == "stopped"}
        self.assertTrue({"agent", "lidar"}.issubset(stopped))

    def test_exited_launch_leader_does_not_hide_live_group(self):
        # wait(leader) alone would leave the sleeping grandchild behind.
        self.start(TEST_LEADER_EXIT="1")
        self.assertNotEqual(self.process.wait(timeout=30), 0)
        self.assertTrue(self.state("stopped.json")["groups_exited"])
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

    def test_missing_owner_proof_blocks_stop_and_replacement(self):
        # Killing only the supervisor must never permit a replacement over live hardware.
        self.start()
        wait_until(lambda: len(self.events()) >= 4)
        previous = self.state("current.json")
        self.process.kill()
        self.process.wait(timeout=5)
        runtime = self.live / ".runtime"
        (runtime / "stopped.json").write_text('{"run_id":"old", "groups_exited":true}')
        self.assertNotEqual(self.stop().returncode, 0)
        self.start()
        self.assertNotEqual(self.process.wait(timeout=5), 0)
        self.assertEqual(len(self.events()), 4)
        self.assertEqual(self.state("current.json"), previous)

    def test_successful_restart_does_not_accept_previous_request_or_receipt(self):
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


if __name__ == "__main__":
    unittest.main()
