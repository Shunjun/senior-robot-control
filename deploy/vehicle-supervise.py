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
from dataclasses import dataclass
from pathlib import Path

# Reuse the existing optional capture retry interval for process recovery.
RETRY_SECONDS = 2
SCOPE_ENV = "SENIOR_VEHICLE_GROUP"
START_DEPENDENCIES = {
    "lidar": ("chassis", "agent"),
    "localization": ("chassis", "agent", "lidar"),
}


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


def stage_ready(
    name: str, receipt: dict, run_id: str, *, readiness_since: int | None = None
) -> bool:
    if name in {"chassis", "agent", "camera"}:
        return True
    if receipt.get("run_id") != run_id:
        return False
    if readiness_since is not None and receipt.get("readiness_since") != readiness_since:
        return False
    inputs = receipt.get("inputs")
    if not isinstance(inputs, list) or not all(isinstance(item, str) for item in inputs):
        return False
    required = {"wheel", "imu", "installation"}
    if name == "localization":
        required.add("raw")
    return required <= set(inputs)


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


def positive_calibration(value):
    try:
        return type(value) in (int, float) and math.isfinite(value) and value > 0
    except OverflowError:
        return False


def terrain_environment(config, environment):
    topic = "/lidar/terrain_sweep" if config.get("terrain_enabled") is True else ""
    environment["SENIOR_TERRAIN_SWEEP"] = topic
    braking = config.get("terrain_braking")
    for axis, key in (
        ("linear_mps2", "SENIOR_TERRAIN_BRAKE_MPS2"),
        ("angular_rps2", "SENIOR_TERRAIN_YAW_BRAKE_RPS2"),
    ):
        environment.pop(key, None)
        if not topic:
            continue
        value = braking.get(axis) if isinstance(braking, dict) else None
        if positive_calibration(value):
            environment[key] = str(float(value))
        else:
            print(
                f"Terrain navigation missing terrain_braking.{axis}, axis unavailable",
                file=sys.stderr,
                flush=True,
            )
    return topic


def terrain_args(topic, body_args, minimum, capability=None):
    if not topic:
        return []
    calibrated = []
    if (
        isinstance(capability, list)
        and len(capability) == 4
        and all(positive_calibration(v) for v in capability)
    ):
        calibrated = ["-p", "terrain_capability:=" + json.dumps(list(map(float, capability)))]
    return [
        *body_args,
        *calibrated,
        "-p",
        f"min_range:={float(minimum)}",
        "-p",
        f"terrain_sweep_topic:={topic}",
        "-p",
        "depth_topic:=/camera/depth/image_raw",
        "-p",
        "depth_info_topic:=/camera/depth/camera_info",
    ]


def driver_minimum(path):
    import yaml

    params = yaml.safe_load(path.read_text())
    if not isinstance(params, dict):
        raise ValueError("invalid lidar parameters")
    # The launch fixes both the namespace and the driver node name.
    namespace = params.get("x10", params.get("/x10", {}))
    node = namespace.get("lslidar_driver_node", params.get("lslidar_driver_node", {}))
    node = params.get("/x10/lslidar_driver_node", node)
    defaults = params.get("/**", {}).get("ros__parameters", {})
    return node.get("ros__parameters", {}).get("min_range", defaults.get("min_range", 0.15))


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


def group_has_live_members(group: int) -> bool:
    """One shutdown-boundary snapshot, including descendants after leader exit.

    No runtime-wide polling. Zombies have exited and hold no hardware resources.
    This proves membership only in the tracked group, never a detached session.
    """
    if sys.platform == "linux":
        try:
            os.killpg(group, 0)
        except ProcessLookupError:
            return False
        except PermissionError:
            pass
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


def marked_pids(variable: str, value: str) -> set[int]:
    """Find inherited ownership at cleanup boundaries, including independent Nav2 sessions."""
    marker = f"{variable}={value}".encode()
    if sys.platform != "linux":
        # //Compatible: portable process fixtures inspect the BSD process table.
        rows = subprocess.run(
            ["ps", "eww", "-axo", "pid=,uid=,stat=,command="],
            check=True,
            capture_output=True,
        ).stdout.splitlines()
        return {
            int(fields[0])
            for row in rows
            if len(fields := row.split()) >= 4
            and int(fields[1]) == os.geteuid()
            and not fields[2].startswith(b"Z")
            and marker in fields[3:]
        }

    pids = set()
    for process in Path("/proc").iterdir():
        if not process.name.isdigit():
            continue
        try:
            if process.stat().st_uid != os.geteuid():
                continue
            fields = (process / "stat").read_bytes().rpartition(b")")[2].split()
            if fields[0] not in {b"Z", b"X", b"x"} and marker in (
                process / "environ"
            ).read_bytes().split(b"\0"):
                pids.add(int(process.name))
        except (FileNotFoundError, ProcessLookupError):
            continue
        except PermissionError:
            # Other same-UID programs can be non-dumpable. Vehicle children
            # run with ordinary process credentials and inherit this marker.
            continue
    return pids


def signal_member(pid: int, marker: bytes, number: int) -> None:
    try:
        if sys.platform == "linux":
            # A pidfd pins the target between the exact marker check and signal.
            descriptor = os.pidfd_open(pid)
            try:
                if marker in Path(f"/proc/{pid}/environ").read_bytes().split(b"\0"):
                    signal.pidfd_send_signal(descriptor, number)
            finally:
                os.close(descriptor)
        else:
            # //Compatible: macOS fixtures recheck ownership immediately before signaling.
            result = subprocess.run(
                ["ps", "eww", "-p", str(pid), "-o", "command="],
                capture_output=True,
            )
            if result.returncode == 0 and marker in result.stdout.split():
                os.kill(pid, number)
    except (FileNotFoundError, ProcessLookupError):
        pass


def stop_group(child: subprocess.Popen, owner: str, first_signal: int) -> None:
    marker = f"{SCOPE_ENV}={owner}".encode()
    for stage, (number, grace) in enumerate(
        ((first_signal, 6), (signal.SIGTERM, 2), (signal.SIGKILL, 2))
    ):
        child.poll()
        live = marked_pids(SCOPE_ENV, owner)
        # Let an intact launch leader forward the first signal and reap its nodes.
        targets = {child.pid} if stage == 0 and child.pid in live else live
        for pid in targets:
            signal_member(pid, marker, number)
        deadline = time.monotonic() + grace
        while time.monotonic() < deadline:
            if (
                child.poll() is not None
                and not marked_pids(SCOPE_ENV, owner)
                and not group_has_live_members(child.pid)
            ):
                return
            time.sleep(0.05)
    raise RuntimeError("tracked process group shutdown unconfirmed")


@dataclass
class Group:
    command: list[str] | None
    child: subprocess.Popen | None = None
    owner: str = ""
    started_at: int = 0
    retry_at: float = 0
    cleanup: Future | None = None

    def begin_cleanup(self, executor: ThreadPoolExecutor, first_signal: int) -> None:
        if self.child is not None and self.cleanup is None:
            self.cleanup = executor.submit(stop_group, self.child, self.owner, first_signal)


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
    groups: dict[str, Group] = {}
    started = set()
    owners = {}
    current = {
        "run_id": run_id,
        "groups": [],
        "owners": owners,
        "readiness_since": time.time_ns(),
    }
    stopping = False
    executor = ThreadPoolExecutor(thread_name_prefix="vehicle-stop")

    def stop_requested():
        return stopping or read_runtime_record(directory / "request.json").get("run_id") == run_id

    def save_current():
        current["groups"] = [group.child.pid for group in groups.values() if group.child]
        current["waiting_for"] = next(
            (name for name in groups if name != "camera" and name not in owners), None
        )
        write_json(directory / "current.json", current)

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
        environment["SENIOR_STARTUP_STATE"] = str(directory / "current.json")
        environment["SENIOR_STARTUP_LIDAR_PARAMETERS"] = str(overlay / "live-n10plus.yaml")
        terrain_topic = terrain_environment(config, environment)
        installed_args = []
        localization = (
            project_dir or live
        ) / "native-install/libexec/minimal_vehicle/vehicle_telemetry_node"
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
        groups = {name: Group(command) for name, command in commands}
        if config.get("camera_enabled", True) is not False:
            groups["camera"] = Group(None)
        while not stop_requested():
            now = time.monotonic()
            for name, group in groups.items():
                if group.child is None or group.child.poll() is None:
                    continue
                if name in owners:
                    del owners[name]
                    if name != "camera":
                        current["readiness_since"] = time.time_ns()
                    save_current()
                    print(f"Vehicle {name} exited; recovering its group.", file=sys.stderr)
                if group.cleanup is None and now >= group.retry_at:
                    group.begin_cleanup(
                        executor, signal.SIGTERM if name == "agent" else signal.SIGINT
                    )
                if group.cleanup is None or not group.cleanup.done():
                    continue
                try:
                    group.cleanup.result()
                except (OSError, ValueError, RuntimeError, subprocess.SubprocessError):
                    print(f"Vehicle {name} cleanup unconfirmed; retrying.", file=sys.stderr)
                else:
                    group.child = None
                    save_current()
                group.cleanup = None
                group.retry_at = now + RETRY_SECONDS

            try:
                observed = read_runtime_record(directory / "current.json")
            except OSError:
                observed = None
            receipt = {}
            if observed != current:
                # Publish a new observation boundary after an unreadable or damaged record.
                current["readiness_since"] = time.time_ns()
                try:
                    save_current()
                except OSError:
                    # An unrecordable replacement cannot be supervised safely.
                    time.sleep(0.1)
                    continue
            else:
                try:
                    receipt = read_runtime_record(directory / "ready.json")
                except OSError:
                    pass
            for name, group in groups.items():
                if stop_requested():
                    break
                if group.child is not None or now < group.retry_at:
                    continue
                if (
                    name == "camera"
                    and not {"chassis", "agent", "lidar", "localization"} <= started
                ):
                    continue
                if any(
                    required not in owners or groups[required].child.poll() is not None
                    for required in START_DEPENDENCIES.get(name, ())
                ):
                    continue
                if not stage_ready(
                    name, receipt, run_id, readiness_since=current["readiness_since"]
                ):
                    continue

                child_environment = {**environment, SCOPE_ENV: uuid.uuid4().hex}
                try:
                    command = group.command
                    if name == "agent":
                        child_environment["SENIOR_VEHICLE_TOKEN"] = credentials(
                            control, config, credential_file
                        )
                    elif name == "lidar":
                        body_args = body_filter_args(config.get("vehicle_dimensions"), receipt)
                        command = command + body_args
                        if terrain_topic:
                            installed_args = terrain_args(
                                terrain_topic,
                                body_args,
                                driver_minimum(overlay / "live-n10plus.yaml"),
                                config.get("terrain_capability"),
                            )
                    elif name == "localization":
                        command = command + installed_args
                    elif name == "camera":
                        command = camera_command(
                            project_dir or live,
                            depth=config.get("camera_depth_enabled", True) is not False,
                        )
                    if stop_requested():
                        break
                    group.started_at = time.time_ns()
                    group.child = subprocess.Popen(
                        command,
                        cwd=project_dir or live,
                        env=child_environment,
                        start_new_session=True,
                    )
                except (ImportError, LookupError, OSError, ValueError, subprocess.SubprocessError):
                    print(f"Vehicle {name} start failed; retrying.", file=sys.stderr)
                    group.retry_at = now + RETRY_SECONDS
                    continue
                finally:
                    child_environment.pop("SENIOR_VEHICLE_TOKEN", None)
                group.owner = child_environment[SCOPE_ENV]
                owners[name] = {
                    "started_at": group.started_at,
                    "pid": group.child.pid,
                    "generation": group.owner,
                }
                started.add(name)
                save_current()
            time.sleep(0.1)
    except (OSError, ValueError, RuntimeError):
        # Never include credential contents or arbitrary JSON parse errors in journald.
        print("Vehicle runtime failed; shutting down tracked groups.", file=sys.stderr, flush=True)
        code = 1
    finally:
        confirmed = True
        camera = groups.get("camera")
        if camera is not None:
            camera.begin_cleanup(executor, signal.SIGINT)
        # Stop Agent first so the chassis can still receive its zero speed.
        for name in ("agent", "localization", "lidar", "chassis", "camera"):
            group = groups.get(name)
            if group is None or group.child is None:
                continue
            try:
                group.begin_cleanup(executor, signal.SIGTERM if name == "agent" else signal.SIGINT)
                group.cleanup.result()
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
                print(
                    f"Vehicle {name} shutdown unconfirmed ({type(error).__name__}).",
                    file=sys.stderr,
                )
                confirmed = False
        executor.shutdown()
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
            if "owners" in settled:
                return int(bool(marked_pids("SENIOR_STARTUP_RUN", run_id)))
            # //Compatible: historical records have only process-group IDs.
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
            previous = read_runtime_record(directory / "current.json")
            previous_run = previous.get("run_id")
            if live_main_pids(previous) or (
                isinstance(previous_run, str)
                and previous_run
                and marked_pids("SENIOR_STARTUP_RUN", previous_run)
            ):
                raise RuntimeError("previous vehicle process still running")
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
