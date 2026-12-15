"""Own required vehicle process groups and optional ASTRA capture."""

import argparse
import fcntl
import json
import math
import os
import signal
import stat
import subprocess
import sys
import tempfile
import time
import uuid
from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path

# Reuse the camera demand retry interval after a failed start or a settled exit.
CAMERA_RETRY_SECONDS = 2


class ProcessCheckError(OSError):
    """A recorded session leader could not be identified."""

    def __init__(self, pid: int) -> None:
        super().__init__(f"could not check recorded vehicle main process {pid}")


def read_json(path: Path) -> dict:
    value = json.loads(path.read_text())
    if not isinstance(value, dict):
        raise ValueError("expected JSON object")
    return value


def read_runtime_record(path: Path) -> dict:
    # //Compatible: missing or damaged historical records carry no run identity.
    try:
        return read_json(path)
    except (FileNotFoundError, ValueError):
        return {}


def recorded_pids(current: dict) -> list[int]:
    groups = current.get("groups")
    if not isinstance(groups, list):
        return []
    return [pid for pid in groups if type(pid) is int and pid > 0]


def live_main_pids(current: dict) -> list[int]:
    """Identify recorded direct children by session and their inherited run identity."""
    run_id = current.get("run_id")
    if not isinstance(run_id, str) or not run_id:
        return []
    # //Compatible: older supervisors already gave every recorded leader this run marker.
    marker = f"SENIOR_STARTUP_RUN={run_id}".encode()
    return [pid for pid in recorded_pids(current) if main_matches(pid, marker)]


def is_session_leader(pid: int) -> bool:
    try:
        return os.getsid(pid) == pid
    except (ProcessLookupError, OverflowError):
        return False
    except OSError:
        raise ProcessCheckError(pid) from None


def linux_session_leader(pid: int, process: Path) -> bool:
    try:
        fields = (process / "stat").read_text(errors="replace").rpartition(")")[2].split()
    except OSError:
        fields = []
    if len(fields) > 3:
        return fields[0] not in {"Z", "X", "x"} and fields[3] == str(pid)
    # A hidden /proc entry can look missing even while the PID still exists.
    return is_session_leader(pid)


def linux_run_matches(pid: int, marker: bytes) -> bool:
    process = Path(f"/proc/{pid}")
    if not linux_session_leader(pid, process):
        return False
    try:
        return marker in (process / "environ").read_bytes().split(b"\0")
    except OSError:
        if not linux_session_leader(pid, process):
            return False
        raise ProcessCheckError(pid) from None


def main_matches(pid: int, marker: bytes) -> bool:
    if sys.platform == "linux":
        return linux_run_matches(pid, marker)
    if not is_session_leader(pid):
        return False
    # //Compatible: macOS isolation tests read the process environment through ps.
    result = subprocess.run(["ps", "eww", "-p", str(pid), "-o", "command="], capture_output=True)
    return result.returncode == 0 and marker in result.stdout.split()


def stage_ready(name: str, receipt: dict, run_id: str) -> bool:
    if name in {"chassis", "agent"}:
        return True
    if receipt.get("run_id") != run_id:
        return False
    required = {"wheel", "imu", "installation"}
    if name == "localization":
        required.add("raw")
    return required <= set(receipt.get("inputs", []))


def lidar_command(overlay: Path, serial_port: str) -> list[str]:
    executable = overlay / "lib/lslidar_driver/lslidar_driver_node"
    # //Compatible: existing colcon overlays can use an isolated package prefix.
    if not executable.is_file():
        executable = overlay / "lslidar_driver/lib/lslidar_driver/lslidar_driver_node"
    return [
        "/bin/bash",
        "-ec",
        'source "$1/local_setup.bash"; shift; exec "$@"',
        "vehicle-lidar",
        str(overlay),
        str(executable),
        "--ros-args",
        "-r",
        "__ns:=/x10",
        "-r",
        "__node:=lslidar_driver_node",
        "--params-file",
        str(overlay / "live-n10plus.yaml"),
        "-p",
        "serial_port:=" + serial_port,
    ]


def camera_command(project: Path, *, depth: bool) -> list[str]:
    from ament_index_python.packages import get_package_prefix

    executable = Path(get_package_prefix("astra_camera")) / "lib/astra_camera/astra_camera_node"
    params = project / "ros2/src/senior_robot/config/astra_capture.yaml"
    if not params.is_file():
        raise FileNotFoundError(params)
    return [
        str(executable),
        "--ros-args",
        "-r",
        "__ns:=/camera",
        "-r",
        "__node:=camera",
        "--params-file",
        str(params),
        "-p",
        "enable_color:=true",
        "-p",
        f"enable_depth:={str(depth).lower()}",
        "-p",
        "enable_ir:=false",
        "-p",
        "enable_point_cloud:=false",
        "-p",
        "enable_colored_point_cloud:=false",
    ]


def body_filter_args(dimensions, receipt: dict) -> list[str]:
    """Bind this run's measured rectangle and static installation to the driver."""
    projection = receipt.get("body_from_lidar_xy")
    frames = receipt.get("frames")
    if not isinstance(frames, dict):
        print("Lidar body filter disabled: installation frames missing", file=sys.stderr)
        return []
    sensor = frames.get("lidar")
    if not isinstance(dimensions, dict):
        print("Lidar body filter disabled: vehicle_dimensions missing", file=sys.stderr)
        return []
    length, width = dimensions.get("length_m"), dimensions.get("width_m")
    if (
        not isinstance(projection, list)
        or len(projection) != 6
        or not isinstance(sensor, str)
        or not sensor
        or frames.get("body") != "base_footprint"
        or not all(
            type(v) in (int, float) and math.isfinite(v) for v in (length, width, *projection)
        )
        or length <= 0
        or width <= 0
    ):
        print("Lidar body filter disabled: invalid dimensions or installation", file=sys.stderr)
        return []
    values = [float(v) for v in (length, width, *projection)]
    return [
        "-p",
        "body_filter_frame:=" + json.dumps(sensor),
        "-p",
        "body_filter:=" + json.dumps(values),
    ]


def write_json(path: Path, value: dict) -> None:
    fd, temporary = tempfile.mkstemp(dir=path.parent, prefix=".pending-")
    try:
        with os.fdopen(fd, "w") as handle:
            json.dump(value, handle)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def runtime_directory(live: Path) -> Path:
    directory = live / ".runtime"
    directory.mkdir(mode=0o700, exist_ok=True)
    info = directory.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_mode & 0o077 or info.st_uid != os.geteuid():
        raise ValueError("runtime directory must be private and owned by the service user")
    return directory


def open_lock(directory: Path) -> int:
    fd = os.open(directory / "owner.lock", os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    info = os.fstat(fd)
    if not stat.S_ISREG(info.st_mode) or info.st_mode & 0o077 or info.st_uid != os.geteuid():
        os.close(fd)
        raise ValueError("invalid owner lock")
    return fd


def credentials(control: Path, config: dict, credential_file: Path | None = None) -> str:
    info = control.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_mode & 0o077:
        raise ValueError("pairing directory must be private")
    fd = os.open(credential_file or control / "device.json", os.O_RDONLY | os.O_NOFOLLOW)
    try:
        private = os.fstat(fd)
        if (
            not stat.S_ISREG(private.st_mode)
            or private.st_mode & 0o077
            or private.st_uid != info.st_uid
            or private.st_size > 4096
        ):
            raise ValueError("invalid credential file")
        value = json.loads(os.read(fd, 4097))
    finally:
        os.close(fd)
    if (
        not isinstance(value, dict)
        or value.get("robot_id") != config.get("robot_id")
        or not isinstance(value.get("device_token"), str)
        or not 1 <= len(value["device_token"]) <= 256
    ):
        raise ValueError("invalid paired identity")
    return value["device_token"]


def group_exists(group: int) -> bool:
    try:
        os.killpg(group, 0)
        return True
    except ProcessLookupError:
        return False


def group_has_live_members(group: int) -> bool:
    """One shutdown-boundary snapshot, including descendants after leader exit.

    No runtime-wide polling. Zombies have exited and hold no hardware resources.
    This proves membership only in the tracked group, never a detached session.
    """
    if not group_exists(group):
        return False
    if sys.platform == "linux":
        for entry in Path("/proc").iterdir():
            if not entry.name.isdigit():
                continue
            try:
                fields = (entry / "stat").read_text().rsplit(")", 1)[1].split()
            except (FileNotFoundError, ProcessLookupError):
                continue
            if int(fields[2]) == group and fields[0] not in {"Z", "X"}:
                return True
        return False
    # //Compatible: local macOS isolation tests use ps instead of Linux /proc.
    result = subprocess.run(
        ["ps", "-axo", "pgid=,stat="], check=True, capture_output=True, text=True
    )
    return any(
        int(row.split()[0]) == group and not row.split()[1].startswith("Z")
        for row in result.stdout.splitlines()
    )


def stop_group(child: subprocess.Popen, first_signal: int) -> None:
    # The session/group was created by this supervisor. Keep its PGID even after poll() reaps
    # the launch leader: descendants can still own the same group and hardware descriptors.
    for number, grace in ((first_signal, 6), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
        child.poll()
        if not group_has_live_members(child.pid):
            child.wait()
            return
        try:
            os.killpg(child.pid, number)
        except ProcessLookupError:
            pass
        deadline = time.monotonic() + grace
        while time.monotonic() < deadline:
            child.poll()
            if not group_exists(child.pid):
                child.wait()
                return
            time.sleep(0.05)
    child.poll()
    if group_has_live_members(child.pid):
        raise RuntimeError("tracked process group shutdown unconfirmed")
    child.wait()


class CameraCapture:
    """Track one optional process group, including asynchronous cleanup before replacement."""

    def __init__(self, project: Path, environment: dict[str, str], *, depth: bool) -> None:
        self.project = project
        self.environment = environment
        self.depth = depth
        self.child: subprocess.Popen | None = None
        self.cleanup: Future | None = None
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="camera-stop")
        self.retry_at = 0.0
        self.reported_start_error = False

    def _stop(self) -> None:
        if self.child is not None and self.cleanup is None:
            self.cleanup = self.executor.submit(stop_group, self.child, signal.SIGINT)

    def poll(self, groups: list[int]) -> bool:
        """Return whether the persisted group list needs to be updated."""
        now = time.monotonic()
        if self.child is not None:
            if self.cleanup is None and self.child.poll() is not None and now >= self.retry_at:
                print("Optional ASTRA capture exited; cleaning its group.", file=sys.stderr)
                self._stop()
            if self.cleanup is None or not self.cleanup.done():
                return False
            try:
                self.cleanup.result()
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError):
                print("Optional ASTRA group exit unconfirmed; retrying cleanup.", file=sys.stderr)
            else:
                groups.remove(self.child.pid)
                self.child = None
            self.cleanup = None
            self.retry_at = now + CAMERA_RETRY_SECONDS
            return self.child is None
        if now < self.retry_at:
            return False
        try:
            self.child = subprocess.Popen(
                camera_command(self.project, depth=self.depth),
                cwd=self.project,
                env=self.environment,
                start_new_session=True,
            )
        except (ImportError, OSError, LookupError, ValueError):
            if not self.reported_start_error:
                print("Optional ASTRA capture unavailable; retrying.", file=sys.stderr)
                self.reported_start_error = True
            self.retry_at = now + CAMERA_RETRY_SECONDS
            return False
        self.reported_start_error = False
        groups.append(self.child.pid)
        return True

    def begin_shutdown(self) -> None:
        self._stop()

    def finish_shutdown(self) -> None:
        try:
            if self.cleanup is not None:
                self.cleanup.result()
        finally:
            self.executor.shutdown()


def supervise(
    live: Path,
    control: Path,
    overlay: Path,
    directory: Path,
    *,
    config_path: Path | None = None,
    credential_file: Path | None = None,
    ros_domain: int | None = None,
    project_dir: Path | None = None,
) -> int:
    run_id = uuid.uuid4().hex
    children: list[tuple[str, subprocess.Popen]] = []
    current = {"run_id": run_id, "groups": []}
    stopping = False
    camera = None

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, request_stop)
    write_json(directory / "current.json", current)
    code = 0
    try:
        config_path = config_path or control / "config.json"
        config = read_json(config_path)
        token = credentials(control, config, credential_file)
        # //Compatible: hand-installed runtime still reads its original control config.
        domain = (
            ros_domain
            if ros_domain is not None
            else read_json(control / "config.json").get("ros_domain")
        )
        # //Compatible: preserve the previous absent/null ROS domain default of zero.
        if domain is None:
            domain = 0
        if type(domain) is not int or not 0 <= domain <= 232:
            raise ValueError("invalid existing ROS domain")
        if (
            not (overlay / "local_setup.bash").is_file()
            or not (overlay / "live-n10plus.yaml").is_file()
        ):
            raise ValueError("installed lidar overlay is unavailable")
        environment = dict(os.environ)
        environment.pop("SENIOR_VEHICLE_TOKEN", None)
        # //Compatible: retired caller credentials must never reach hardware children.
        environment.pop("MINIMAL_VEHICLE_TOKEN", None)
        environment["ROS_DOMAIN_ID"] = str(domain)
        environment["SENIOR_STARTUP_RUN"] = run_id
        environment["SENIOR_STARTUP_TIME"] = str(time.time())
        environment["SENIOR_STARTUP_RECEIPT"] = str(directory / "ready.json")
        environment["SENIOR_STARTUP_LIDAR_PARAMETERS"] = str(overlay / "live-n10plus.yaml")
        localization = (
            project_dir or live
        ) / "native-install/libexec/minimal_vehicle/vehicle_telemetry_node"
        if not localization.is_file():
            raise RuntimeError("missing localization executable")
        wheel = config.get("odom_topic") or "/odom"
        if wheel.lstrip("/") == "odom_combined":
            raise ValueError("wheel odometry cannot be the fused output")
        commands = [
            (
                "chassis",
                [
                    sys.executable,
                    "-Bu",
                    "-m",
                    "minimal_vehicle.chassis",
                    "--config",
                    str(config_path),
                ],
            ),
            (
                "agent",
                [
                    sys.executable,
                    "-Bu",
                    "-m",
                    "minimal_vehicle.agent",
                    "--config",
                    str(config_path),
                ],
            ),
            (
                "lidar",
                lidar_command(overlay, config.get("lidar_serial_port", "/dev/wheeltec_lidar")),
            ),
            (
                "localization",
                [
                    str(localization),
                    "--ros-args",
                    "-p",
                    "timed_sweep_topic:=/lidar/timed_sweep",
                    "-p",
                    "wheel_topic:=" + wheel,
                    "-p",
                    "raw_imu_topic:="
                    + config.get("imu_calibration", {}).get("raw_topic", "/imu/data_raw"),
                ],
            ),
        ]
        if config.get("camera_enabled", True) is not False:
            camera = CameraCapture(
                project_dir or live,
                environment,
                depth=config.get("camera_depth_enabled", True) is not False,
            )
        pending = iter(commands)
        next_child = next(pending, None)
        while not stopping:
            if read_runtime_record(directory / "request.json").get("run_id") == run_id:
                break
            if any(child.poll() is not None for _, child in children):
                raise RuntimeError("required vehicle child exited")
            if next_child is None:
                if camera is not None and camera.poll(current["groups"]):
                    write_json(directory / "current.json", current)
                time.sleep(0.1)
                continue
            name, command = next_child
            receipt = read_runtime_record(directory / "ready.json")
            if not stage_ready(name, receipt, run_id):
                time.sleep(0.1)
                continue
            child_environment = dict(environment)
            if name == "agent":
                child_environment["SENIOR_VEHICLE_TOKEN"] = token
            if name == "lidar":
                command = command + body_filter_args(config.get("vehicle_dimensions"), receipt)
            child = subprocess.Popen(
                command, cwd=project_dir or live, env=child_environment, start_new_session=True
            )
            children.append((name, child))
            current["groups"].append(child.pid)
            next_child = next(pending, None)
            current["waiting_for"] = next_child[0] if next_child is not None else None
            write_json(directory / "current.json", current)
            if name == "agent":
                del token
    except (OSError, ValueError, RuntimeError):
        # Never include credential contents or arbitrary JSON parse errors in journald.
        print("Vehicle runtime failed; shutting down tracked groups.", file=sys.stderr, flush=True)
        code = 1
    finally:
        confirmed = True
        if camera is not None:
            camera.begin_shutdown()
        # Reverse spawn order: Agent must exit while chassis can still accept its zero speed.
        ordered = sorted(
            children,
            key=lambda entry: {"agent": 0, "localization": 1, "lidar": 2, "chassis": 3}[entry[0]],
        )
        for name, child in ordered:
            try:
                stop_group(child, signal.SIGTERM if name == "agent" else signal.SIGINT)
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError):
                confirmed = False
        if camera is not None:
            try:
                camera.finish_shutdown()
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError):
                confirmed = False
        if not confirmed:
            print(
                "Tracked group shutdown unconfirmed; preserve runtime evidence.",
                file=sys.stderr,
                flush=True,
            )
            code = 1
    return code


def stop(directory: Path, lock: int) -> int:
    current = read_json(directory / "current.json")
    run_id = current["run_id"]
    write_json(directory / "request.json", {"run_id": run_id})
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        if read_json(directory / "current.json").get("run_id") != run_id:
            return 1
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            time.sleep(0.1)
            continue
        try:
            settled = read_json(directory / "current.json")
            if settled.get("run_id") != run_id:
                return 1
            # The lock serializes this check with a replacement. Confirm actual
            # group exit, including descendants of any leader already reaped.
            return int(any(group_has_live_members(pid) for pid in recorded_pids(settled)))
        finally:
            fcntl.flock(lock, fcntl.LOCK_UN)
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("run", "stop"))
    parser.add_argument("--live-dir", type=Path, required=True)
    parser.add_argument("--control-dir", type=Path)
    parser.add_argument("--lidar-overlay", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--credentials", type=Path)
    parser.add_argument("--ros-domain", type=int)
    parser.add_argument("--project-dir", type=Path)
    args = parser.parse_args()
    if not args.live_dir.is_absolute():
        parser.error("live directory must be absolute")
    if args.action == "run" and (args.control_dir is None or args.lidar_overlay is None):
        parser.error("run requires control directory and installed lidar overlay")
    if args.config is not None and not args.config.is_absolute():
        parser.error("config must be absolute")
    if args.project_dir is not None and not args.project_dir.is_absolute():
        parser.error("project directory must be absolute")
    if args.credentials is not None and (
        not args.credentials.is_absolute() or args.credentials.parent != args.control_dir
    ):
        parser.error("credentials must stay in the selected private control directory")
    os.umask(0o077)
    try:
        if args.action == "run":
            assert args.control_dir is not None
            info = args.control_dir.lstat()
            if (
                not args.control_dir.is_absolute()
                or args.control_dir.resolve() != args.control_dir
                or not stat.S_ISDIR(info.st_mode)
                or info.st_mode & 0o077
            ):
                raise ValueError("control directory must be private and canonical")
        directory = runtime_directory(args.live_dir)
        lock = open_lock(directory)
        legacy_lock = None
        try:
            if args.action == "stop":
                return stop(directory, lock)
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            # //Compatible: exclude the original real runtime for this control directory.
            assert args.control_dir is not None
            legacy_lock = os.open(
                args.control_dir / ".agent-service.lock",
                os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW,
                0o600,
            )
            info = os.fstat(legacy_lock)
            if not stat.S_ISREG(info.st_mode) or info.st_mode & 0o077:
                raise ValueError("invalid legacy exclusion lock")
            fcntl.flock(legacy_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            if live_main_pids(read_runtime_record(directory / "current.json")):
                raise RuntimeError("previous vehicle main process still running")
            return supervise(
                args.live_dir,
                args.control_dir,
                args.lidar_overlay,
                directory,
                config_path=args.config,
                credential_file=args.credentials,
                ros_domain=args.ros_domain,
                project_dir=args.project_dir,
            )
        finally:
            if legacy_lock is not None:
                os.close(legacy_lock)
            os.close(lock)
    except ProcessCheckError as error:
        print(error, file=sys.stderr)
        return 1
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.SubprocessError):
        print("Vehicle runtime ownership or shutdown could not be confirmed.", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
