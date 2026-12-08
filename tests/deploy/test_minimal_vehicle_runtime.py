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
role = "agent" if "--config" in sys.argv else (
    "lidar" if "lslidar_driver" in sys.argv else "chassis")
def record(event):
    with (root / "events").open("a") as f:
        f.write(json.dumps({"role": role, "event": event, "pid": os.getpid(),
            "token": os.environ.get("MINIMAL_VEHICLE_TOKEN"),
            "domain": os.environ.get("ROS_DOMAIN_ID"), "argv": sys.argv,
            "overlay": os.environ.get("TEST_OVERLAY")}) + "\\n")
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
        self.control = self.root / "control"
        self.control.mkdir(mode=0o700)
        credentials = self.control / "device.json"
        credentials.write_text(json.dumps({"robot_id": "test", "device_token": "secret-test"}))
        credentials.chmod(0o600)
        (self.control / "config.json").write_text('{"ros_domain": 183}')
        (self.live / "vehicle.json").write_text('{"robot_id": "test"}')
        (self.live / "maps").mkdir()
        (self.live / "maps/sentinel").write_text("production-data")
        package = self.live / "minimal_vehicle"
        package.mkdir()
        (package / "__init__.py").touch()
        (package / "agent.py").write_text(HELPER)
        self.overlay = self.live / "installed-overlay"
        self.overlay.mkdir()
        (self.overlay / "live-n10plus.yaml").write_text("existing parameters")
        (self.overlay / "local_setup.bash").write_text("export TEST_OVERLAY=selected\n")
        setup = self.root / "setup.bash"
        setup.write_text(":\n")
        executable = self.root / "ros2"
        executable.write_text(f"#!{sys.executable}\n" + HELPER)
        executable.chmod(0o700)
        self.env = dict(os.environ)
        self.env.update(
            PATH=str(self.root) + os.pathsep + self.env.get("PATH", ""),
            TEST_ROOT=str(self.root),
            MINIMAL_VEHICLE_PYTHON=sys.executable,
            MINIMAL_VEHICLE_CONTROL_DIR=str(self.control),
            MINIMAL_VEHICLE_ROS_SETUP=str(setup),
            MINIMAL_VEHICLE_VENDOR_SETUP=str(setup),
            MINIMAL_VEHICLE_TOKEN="must-not-leak-to-hardware",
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
            ["bash", str(DEPLOY / "vehicle-runtime.sh"), "run", str(self.live), str(self.overlay)],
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
        rows = wait_until(lambda: self.events() if len(self.events()) >= 3 else None)
        started = {row["role"]: row for row in rows}
        self.assertEqual(set(started), {"agent", "chassis", "lidar"})
        self.assertEqual(started["agent"]["token"], "secret-test")
        self.assertIsNone(started["lidar"]["token"])
        self.assertIsNone(started["chassis"]["token"])
        self.assertEqual({row["domain"] for row in rows}, {"183"})
        self.assertEqual(started["lidar"]["overlay"], "selected")
        self.assertIn(
            "params_file:=" + str(self.overlay / "live-n10plus.yaml"), started["lidar"]["argv"]
        )
        self.assertIn("turn_on_wheeltec_robot.launch.py", started["chassis"]["argv"])
        current = self.state("current.json")
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=5), 0)
        stopped = [row["role"] for row in self.events() if row["event"] == "stopped"]
        self.assertEqual(stopped[0], "agent")
        self.assertEqual(set(stopped), {"agent", "lidar", "chassis"})
        self.assertEqual(self.state("stopped.json")["run_id"], current["run_id"])
        self.assertEqual((self.live / "maps/sentinel").read_text(), "production-data")

    def test_versioned_entry_separates_code_config_credentials_and_domain(self):
        project = self.root / "versioned project"
        project.mkdir()
        (self.live / "minimal_vehicle").rename(project / "minimal_vehicle")
        config = self.live / "existing-other-name.json"
        (self.live / "vehicle.json").rename(config)
        identity = self.control / "existing-identity.json"
        (self.control / "device.json").rename(identity)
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
                str(setup),
            ],
            env=self.env,
            stdout=self.output,
            stderr=subprocess.STDOUT,
        )
        wait_until(lambda: len([row for row in self.events() if row["event"] == "started"]) == 3)
        started = [row for row in self.events() if row["event"] == "started"]
        self.assertTrue(all(row["domain"] == "191" for row in started))
        self.assertTrue(all(row["token"] is None for row in started if row["role"] != "agent"))
        agent = next(row for row in started if row["role"] == "agent")
        self.assertEqual(agent["token"], "secret-test")
        self.assertIn(str(config), agent["argv"])
        self.assertEqual(self.stop().returncode, 0)
        self.assertEqual(self.process.wait(timeout=10), 0)
        self.assertEqual(before, {path: path.read_bytes() for path in before})
        self.output.seek(0)
        self.assertNotIn("secret-test", self.output.read())

    def test_versioned_environment_check_loads_overlay_without_starting_runtime(self):
        project = self.root / "check-code"
        project.mkdir()
        for package in (
            "minimal_vehicle",
            "sensor_msgs",
            "nav_msgs",
            "geometry_msgs",
            "ament_index_python",
        ):
            directory = project / package
            directory.mkdir()
            (directory / "__init__.py").write_text("")
        (project / "minimal_vehicle/agent.py").write_text("")
        for package in ("sensor_msgs", "nav_msgs", "geometry_msgs"):
            (project / package / "msg.py").write_text("")
        (project / "rclpy.py").write_text("")
        (project / "ament_index_python/packages.py").write_text(
            "import os\ndef get_package_prefix(name):\n"
            "    if name.startswith('lslidar_'): return os.environ['EXPECTED_OVERLAY']\n"
            "    return '/vendor'\n"
        )
        self.env["EXPECTED_OVERLAY"] = str(self.overlay)
        config, identity = self.live / "vehicle.json", self.control / "device.json"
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
                str(setup),
            ],
            env=self.env,
            capture_output=True,
            text=True,
            timeout=10,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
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
        wait_until(lambda: len(self.events()) >= 3)
        previous = self.state("current.json")
        self.process.kill()
        self.process.wait(timeout=5)
        runtime = self.live / ".runtime"
        (runtime / "stopped.json").write_text('{"run_id":"old", "groups_exited":true}')
        self.assertNotEqual(self.stop().returncode, 0)
        self.start()
        self.assertNotEqual(self.process.wait(timeout=5), 0)
        self.assertEqual(len(self.events()), 3)
        self.assertEqual(self.state("current.json"), previous)

    def test_successful_restart_does_not_accept_previous_request_or_receipt(self):
        self.start()
        wait_until(lambda: len(self.events()) >= 3)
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
