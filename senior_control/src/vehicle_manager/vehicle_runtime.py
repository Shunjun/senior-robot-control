"""Read-only configuration and evidence for the sole real-vehicle runtime."""

from __future__ import annotations

import fcntl
import json
import os
import re
import stat
import subprocess
from pathlib import Path
from urllib.parse import urlsplit

from vehicle_manager.agent.pairing import read_credentials
from vehicle_manager.profile import VehicleProfile


def root(profile: VehicleProfile) -> Path:
    if profile.control_dir is None:
        raise ValueError("real vehicle runtime requires --control-dir")
    return profile.control_dir


def paths(profile: VehicleProfile) -> tuple[Path, Path]:
    config, overlay = root(profile) / "config.json", profile.lidar_overlay
    if overlay is None or profile.ros_setup is None:
        raise ValueError("set lidar_overlay and ros_setup explicitly")
    if not config.is_absolute() or not overlay.is_absolute():
        raise ValueError("vehicle paths must be absolute")
    return config, overlay


def arguments(profile: VehicleProfile, action: str = "run") -> list[str]:
    config, overlay = paths(profile)
    if profile.project_dir is None:
        raise ValueError("project_dir is required")
    return [
        "/bin/bash",
        str(profile.project_dir / "deploy/vehicle-runtime.sh"),
        action,
        "--config",
        str(config),
        "--credentials",
        str(profile.credentials),
        "--ros-domain",
        str(profile.ros_domain if profile.ros_domain is not None else 0),
        "--lidar-overlay",
        str(overlay),
        "--python",
        str(profile.project_dir / ".venv/bin/python"),
        "--project-dir",
        str(profile.project_dir),
        "--ros-setup",
        str(profile.ros_setup),
        "--vendor-setup",
        str(profile.vendor_ros_setup),
    ]


def check_environment(profile: VehicleProfile) -> None:
    environment = dict(os.environ)
    environment["SENIOR_VEHICLE_MAPPING"] = "1" if profile.mapping is not None else "0"
    result = subprocess.run(
        arguments(profile, "check"), env=environment, capture_output=True, timeout=15
    )
    if result.returncode:
        raise ValueError("vehicle Python/ROS environment is unavailable")


def writable_directories(profile: VehicleProfile) -> list[Path]:
    return [root(profile)]


def validate(profile: VehicleProfile) -> dict[str, object]:
    """Do not initialize ROS, create data directories, or expose invalid JSON/secrets."""
    try:
        from senior_contracts.settings import DrivingValues

        from minimal_vehicle.driving_settings import drive_config
        from minimal_vehicle.ros_io import ScanSectors
        from minimal_vehicle.slam_io import SlamConfig
    except ImportError:
        raise ValueError("install the same-version contracts and vehicle Python packages") from None

    config, overlay = paths(profile)
    from vehicle_manager.deployment_upgrade import validate_assets

    validate_assets(profile)
    try:
        value = profile.model_dump(mode="json", exclude_none=True)
        if not isinstance(value, dict):
            raise ValueError
        url = urlsplit(value["cloud_url"])
        if (
            url.scheme != "wss"
            or not url.hostname
            or url.username
            or url.password
            or any(char in value["cloud_url"] for char in "\n\r\0")
        ):
            raise ValueError
        for name in ("robot_id", "scan_topic", "twist_topic"):
            if not isinstance(value[name], str) or not value[name].strip():
                raise ValueError
        if "odom_topic" in value and (
            not isinstance(value["odom_topic"], str) or not value["odom_topic"].strip()
        ):
            raise ValueError
        if len(value["robot_id"]) > 128:
            raise ValueError
        if profile.project_dir is not None:
            executable = (
                profile.project_dir
                / "native-install/libexec/minimal_vehicle/vehicle_telemetry_node"
            )
            # //Compatible: old deployments without this program asset keep their process set.
            if executable.exists() and not os.access(executable, os.X_OK):
                raise ValueError
        ScanSectors(**value["scan_sectors"])
        driving = DrivingValues.model_validate(value["driving"])
        drive_config(driving)
        maximum = DrivingValues.model_validate(value.get("driving_maximum", value["driving"]))
        drive_config(maximum)
        for field in DrivingValues.model_fields:
            if field != "degraded_linear_mps" and getattr(driving, field) > getattr(maximum, field):
                raise ValueError
        if profile.database is None or not profile.database.resolve().is_relative_to(root(profile)):
            raise ValueError
        if "mapping" in value:
            mapping = dict(value["mapping"])
            if "storage_path" in mapping:
                raise ValueError
            slam = SlamConfig(**mapping)
            if slam.native_executable is not None:
                executable = Path(slam.native_executable)
                if not executable.is_absolute() or not os.access(executable, os.X_OK):
                    raise ValueError
        if "imu_calibration" in value:
            options = value["imu_calibration"]
            if set(options) - {"raw_topic", "expected_frame_id"}:
                raise ValueError
            for field in ("raw_topic", "expected_frame_id"):
                if field in options and (
                    not isinstance(options[field], str) or not options[field].strip()
                ):
                    raise ValueError
            if not value.get("odom_topic"):
                raise ValueError
    except (OSError, ValueError, KeyError, TypeError):
        raise ValueError(
            "invalid vehicle config; check inline vehicle fields and control data paths"
        ) from None
    if type(profile.ros_domain) is not int and profile.ros_domain is not None:
        raise ValueError("ros_domain must be an integer")
    if not 0 <= (profile.ros_domain or 0) <= 232:
        raise ValueError("ros_domain must be in 0..232")
    if not all((overlay / item).is_file() for item in ("local_setup.bash", "live-n10plus.yaml")):
        raise ValueError("lidar_overlay must be a verified installed N10Plus overlay")
    identity = read_credentials(profile.credentials)
    directory = profile.credentials.parent.lstat()
    if (
        not stat.S_ISDIR(directory.st_mode)
        or directory.st_mode & 0o077
        or profile.credentials.stat().st_uid != directory.st_uid
    ):
        raise ValueError("credentials must belong to their private control directory owner")
    if identity.robot_id != value["robot_id"]:
        raise ValueError("vehicle robot_id differs from existing paired identity")
    return value


def stopped(profile: VehicleProfile, *, require_legacy: bool = False) -> None:
    """Check runtime ownership and, for the retired combined unit, its migration state."""
    base = root(profile)
    if require_legacy:
        # //Compatible: only migration from the original combined runtime uses its IPC and ledger.
        for endpoint in (base / "service.sock", base / "agent.sock", profile.socket):
            if endpoint is not None and os.path.lexists(endpoint):
                raise ValueError("old runtime endpoint remains; shutdown is unconfirmed")
        ledger = base / "module-recovery.json"
        if not ledger.is_file():
            raise ValueError("legacy shutdown has no durable cleanup ledger")
        data = json.loads(ledger.read_bytes())
        if (
            not isinstance(data, dict)
            or data.get("version") != 2
            or data.get("resources") != []
            or data.get("unconfirmed_cleanup") != []
        ):
            raise ValueError("old runtime cleanup ledger is unconfirmed")
    for name in (".agent-service.lock", ".senior-simulator.lock"):
        file = base / name
        if not file.exists():
            continue
        fd = os.open(file, os.O_RDWR | os.O_NOFOLLOW)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        finally:
            os.close(fd)
    directories = [base / ".runtime"]
    # //Compatible: the previous external supervisor stored its lock and PIDs by vehicle.json.
    if profile._upgrade is not None:
        directories.append(Path(profile._upgrade["source"]).parent / ".runtime")
    for directory in dict.fromkeys(directories):
        state = supervisor_state(profile, directory)
        if state is None:
            continue
        locked, live = state
        if locked or live:
            raise ValueError(
                "previous vehicle runtime still owns the lock or has live main processes"
            )


def supervisor_state(profile: VehicleProfile, directory: Path) -> tuple[bool, list[int]] | None:
    from types import ModuleType

    try:
        info = directory.lstat()
    except FileNotFoundError:
        return None
    if not stat.S_ISDIR(info.st_mode) or info.st_mode & 0o077:
        raise ValueError("runtime evidence directory is not private")

    assert profile.project_dir is not None
    script = profile.project_dir / "deploy/vehicle-supervise.py"
    supervisor = ModuleType("vehicle_supervisor")
    # A read-only preflight must not create __pycache__ in installed assets.
    exec(compile(script.read_bytes(), str(script), "exec", dont_inherit=True), supervisor.__dict__)
    locked = False
    try:
        fd = os.open(directory / "owner.lock", os.O_RDWR | os.O_NOFOLLOW)
    except FileNotFoundError:
        fd = None
    try:
        if fd is not None:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                locked = True
        current = supervisor.read_runtime_record(directory / "current.json")
        try:
            return locked, supervisor.live_main_pids(current)
        except supervisor.ProcessCheckError as error:
            raise ValueError(str(error)) from None
    finally:
        if fd is not None:
            os.close(fd)


def host_guard(
    unit: str, *, replacing: bool = False, unit_root: Path = Path("/etc/systemd/system")
) -> str:
    """No automatic takeover of hand-installed or retired explicit-profile services."""
    # //Compatible: retired static owner recognition, never a generated runtime name.
    retired = ["senior-minimal-vehicle.service"]
    retired.extend(
        file.name
        for file in unit_root.glob("senior-agent-*.service")
        if not (
            re.fullmatch(r"senior-agent-[0-9a-f]{16}\.service", file.name)
            and file.is_symlink()
            and file.is_file()
        )
    )
    properties = ""
    for old_unit in retired:
        enabled = subprocess.run(
            ["systemctl", "is-enabled", old_unit],
            capture_output=True,
            text=True,
            timeout=10,
        ).stdout.strip()
        properties = subprocess.run(
            [
                "systemctl",
                "show",
                "-p",
                "ActiveState",
                "-p",
                "MainPID",
                "-p",
                "ControlPID",
                old_unit,
            ],
            check=True,
            capture_output=True,
            text=True,
            timeout=10,
        ).stdout
        if enabled not in {"disabled", "masked", "not-found", ""} or not host_stopped(properties):
            raise ValueError(f"retire and disable the installed {old_unit} before CLI takeover")
    if replacing:
        properties = subprocess.run(
            ["systemctl", "show", "-p", "ActiveState", "-p", "MainPID", "-p", "ControlPID", unit],
            check=True,
            capture_output=True,
            text=True,
            timeout=10,
        ).stdout
        if not host_stopped(properties):
            raise ValueError("stop the owned service and confirm shutdown before redeploying")
    return properties


def host_stopped(properties: str) -> bool:
    values = dict(line.split("=", 1) for line in properties.splitlines() if "=" in line)
    return (
        values.get("ActiveState") in {"inactive", "failed"}
        and values.get("MainPID") == "0"
        and values.get("ControlPID") == "0"
    )


def status(unit: str, profile: VehicleProfile, *, properties: str | None = None) -> int:
    if properties is None:
        properties = subprocess.run(
            ["systemctl", "show", "-p", "ActiveState", unit],
            check=True,
            capture_output=True,
            text=True,
            timeout=10,
        ).stdout
    state = dict(line.split("=", 1) for line in properties.splitlines() if "=" in line)
    active = state.get("ActiveState", "unknown")
    print(f"Process: {active}")
    evidence = "unverified"
    try:
        config, _ = paths(profile)
        runtime = supervisor_state(profile, config.parent / ".runtime")
        if runtime is not None:
            locked, live = runtime
            if locked or live:
                lock_state = "lock held" if locked else "lock clear"
                evidence = f"{lock_state}; {len(live)} live recorded main processes"
            else:
                evidence = "stopped (lock clear; no live recorded main processes)"
    except (OSError, ValueError, subprocess.SubprocessError):
        pass
    print(f"Runtime: {evidence}")
    print("ROS IPC: unavailable (vehicle runtime does not use the legacy IPC)")
    print("Cloud: unverified (service activity is not authenticated heartbeat evidence)")
    return 0 if active == "active" else 1


def main() -> int:
    """Internal read-only container preflight; profile data contains no token."""
    import sys

    try:
        profile = VehicleProfile.model_validate_json(sys.stdin.read())
        validate(profile)
        if sys.argv[1:] in (["stopped"], ["legacy-stopped"]):
            stopped(profile, require_legacy=sys.argv[1:] == ["legacy-stopped"])
        elif sys.argv[1:] == ["check"]:
            check_environment(profile)
        elif sys.argv[1:] != ["validate"]:
            return 2
    except (OSError, ValueError, KeyError, subprocess.SubprocessError):
        print("Vehicle runtime preflight failed.", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
