"""Operator commands for real vehicles and simulation."""

import argparse
import asyncio
import hashlib
import os
import shutil
import subprocess
import sys
from importlib.util import find_spec
from pathlib import Path
from urllib.parse import SplitResult, urlsplit

from vehicle_core.operator_messages import OperatorMetadata
from vehicle_manager.agent.pairing import read_credentials
from vehicle_manager.platform_ports import OperatorPorts
from vehicle_manager.profile import VehicleProfile, load_profile


def validate_pair(
    profile: VehicleProfile, cloud_url: str, name: str, *, ports: OperatorPorts
) -> SplitResult:
    """Run the original preflight before either CLI requests a secret."""
    if profile.control_dir is not None:
        ports.private_directory(profile.control_dir)
    if not profile.credentials.is_absolute():
        raise ValueError("credential path must be absolute")
    if os.path.lexists(profile.credentials):
        raise FileExistsError
    url = urlsplit(cloud_url)
    if url.scheme not in {"https", "wss"} or not url.hostname or url.username or url.password:
        raise ValueError("cloud URL must use TLS")
    if not name.strip():
        raise ValueError("device name is required")
    return url


def _pair(profile: VehicleProfile, cloud_url: str, name: str, *, ports: OperatorPorts) -> None:
    url = validate_pair(profile, cloud_url, name, ports=ports)
    code = ports.getpass("Pairing code: ")
    asyncio.run(
        ports.pair_device(url._replace(scheme="wss").geturl(), code, name, profile.credentials)
    )


def _doctor(profile: VehicleProfile, *, ports: OperatorPorts) -> int:
    if profile.kind == "real":
        return ports.vehicle_doctor(profile)
    problems: list[str] = []
    try:
        if not profile.credentials.is_absolute():
            raise ValueError
        read_credentials(profile.credentials)
    except (OSError, ValueError):
        problems.append("Credentials: provide a private file created by pair.")
    if profile.ros_setup is None or not (
        profile.ros_setup.is_absolute() and profile.ros_setup.is_file()
    ):
        problems.append("ROS build: set ros_setup to the installed workspace setup script.")
    if shutil.which("ros2") is None:
        problems.append("ROS: source the installed ROS environment and run doctor again.")
    if profile.database is None or not (
        profile.database.is_absolute() and profile.database.parent.is_dir()
    ):
        problems.append("Database: provide an absolute path in an existing state directory.")
    if profile.socket is None or not (
        profile.socket.is_absolute()
        and len(os.fsencode(profile.socket)) <= 100
        and profile.socket.parent.is_dir()
    ):
        problems.append("IPC: provide a short absolute socket path in an existing directory.")
    if profile.kind == "simulation":
        try:
            ports.simulation_validate(profile)
        except (OSError, ValueError):
            problems.append(
                "Simulation: check private paths, TLS, emergency stop file and ROS domain."
            )
        if not (shutil.which("gz") or shutil.which("ign")):
            problems.append("Gazebo: source the simulator environment and run doctor again.")
        if shutil.which("xvfb-run") is None:
            problems.append("Display: provide xvfb-run for headless simulation.")
        if profile.video and find_spec("aiortc") is None:
            problems.append("Video: install the optional video dependencies.")
        if profile.credentials.parent.is_dir():
            disk = shutil.disk_usage(profile.credentials.parent)
            print(f"Free disk: {disk.free / 2**30:.1f} GiB")
        if sys.platform == "linux":
            for line in Path("/proc/meminfo").read_text().splitlines():
                if line.startswith("MemAvailable:"):
                    print(f"Available memory: {int(line.split()[1]) / 2**20:.1f} GiB")
                    break
    if problems:
        print("\n".join(problems))
        return 1
    print("Profile paths, credentials and required executables are available.")
    return 0


UNIT_ROOT = Path("/etc/systemd/system")


def _unit(profile_path: Path) -> str:
    if profile_path.name != "config.json":
        raise ValueError("real vehicle unit selection requires --control-dir")
    key = hashlib.sha256(os.fsencode(profile_path.parent)).hexdigest()[:16]
    return f"senior-agent-{key}.service"


def _install_once(path: Path, contents: str, mode: int) -> None:
    import tempfile

    fd, temporary = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as output:
            os.fchmod(output.fileno(), mode)
            output.write(contents)
            output.flush()
            os.fsync(output.fileno())
        os.link(temporary, path)
    finally:
        os.unlink(temporary)


def _deploy(
    profile: VehicleProfile, profile_path: Path, *, dry_run: bool, ports: OperatorPorts
) -> int:
    if (
        profile.kind != "real"
        or profile.control_dir is None
        or profile_path != profile.control_dir / "config.json"
    ):
        raise ValueError("real vehicle deployment requires --control-dir")
    return ports.vehicle_deploy(profile, _unit(profile_path), dry_run=dry_run)


def main(argv: list[str] | None = None, *, ports: OperatorPorts) -> int:
    """//Compatible: original Python CLI syntax; Shell calls execute directly."""
    parser = argparse.ArgumentParser(prog="senior-robot")
    commands = parser.add_subparsers(dest="command", required=True)
    simulation_default = argparse.ArgumentParser(add_help=False)
    selection = simulation_default.add_mutually_exclusive_group()
    selection.add_argument("--profile", type=Path, help="Simulation or pairing JSON profile")
    selection.add_argument(
        "--control-dir",
        type=Path,
        help="Configuration and state directory (default: ~/senior-control)",
    )
    pair = commands.add_parser(
        "pair", parents=[simulation_default], help="exchange a one-time code over HTTPS"
    )
    pair.add_argument("--cloud-url", required=True)
    pair.add_argument("--name", required=True)
    doctor = commands.add_parser(
        "doctor", parents=[simulation_default], help="check the profile without starting services"
    )
    doctor.add_argument("--container", nargs="?", const="ros2", help="Check a Docker container")
    deploy = commands.add_parser(
        "deploy", parents=[simulation_default], help="install the selected real vehicle service"
    )
    deploy.add_argument("--dry-run", action="store_true")
    deploy.add_argument(
        "--container",
        nargs="?",
        const="ros2",
        help="Run inside an existing Docker container (default: ros2)",
    )
    for command in ("start", "stop", "status"):
        lifecycle_parser = commands.add_parser(command, parents=[simulation_default])
        if command == "start":
            lifecycle_parser.add_argument(
                "--headless",
                choices=("true", "false"),
                default="true",
                help="run simulation without a Gazebo window (default: true)",
            )
    args = parser.parse_args(argv)
    return execute(
        args.command,
        profile_path=args.profile,
        control_dir=args.control_dir,
        container=getattr(args, "container", None),
        headless=getattr(args, "headless", "true"),
        dry_run=getattr(args, "dry_run", False),
        cloud_url=getattr(args, "cloud_url", ""),
        name=getattr(args, "name", ""),
        ports=ports,
    )


def execute(
    command: str,
    *,
    profile_path: Path | None = None,
    control_dir: Path | None = None,
    container: str | None = None,
    headless: str = "true",
    dry_run: bool = False,
    cloud_url: str = "",
    name: str = "",
    native_only: bool = False,
    ports: OperatorPorts,
) -> int:
    """Execute a normalized action; operator syntax belongs to the caller."""
    if command not in {
        "pair",
        "pair-preflight",
        "doctor",
        "deploy",
        "start",
        "stop",
        "status",
        "log-route",
    }:
        raise ValueError("unknown operator action")
    explicit_profile = profile_path is not None
    try:
        control_dir = (
            (control_dir or Path.home() / "senior-control").expanduser().absolute()
            if profile_path is None
            else None
        )
        if profile_path is None:
            assert control_dir is not None
            profile_path = control_dir / "config.json"
        profile = load_profile(profile_path, control_dir=control_dir)
        if (
            explicit_profile
            and profile.kind == "real"
            and command not in {"pair", "pair-preflight"}
        ):
            raise ValueError(
                "real vehicle operations require --control-dir; "
                "--profile is for simulation or pairing"
            )
        if container is not None:
            if control_dir is None:
                raise ValueError("container deployment requires --control-dir")
            if profile.kind != "real":
                raise ValueError("container deployment requires a real profile")
            profile = profile.model_copy(update={"container": container})
        if native_only and profile.container is not None:
            raise ValueError("use the Docker command group for a Docker profile")
        if command == "pair-preflight":
            validate_pair(profile, cloud_url, name, ports=ports)
            return 0
        if command == "log-route":
            from vehicle_manager.simulation import _unit as simulation_unit

            print(
                OperatorMetadata(
                    unit=simulation_unit(profile_path)
                    if profile.kind == "simulation"
                    else _unit(profile_path),
                    user=profile.kind == "simulation",
                ).model_dump_json()
            )
            return 0
        if command == "doctor":
            return ports.doctor(profile)
        if command == "deploy":
            return ports.deploy(profile, profile_path, dry_run=dry_run)
        if command != "pair":
            if profile.kind == "simulation":
                if command == "start" and headless == "false":
                    return ports.lifecycle(command, profile_path, profile, headless=False)
                return ports.lifecycle(command, profile_path, profile)
            if profile.kind != "real" or sys.platform != "linux":
                raise ValueError("systemd lifecycle requires a real Linux profile")
            unit = _unit(profile_path)
            if not (ports.unit_root / unit).is_file():
                raise ValueError("deploy the selected profile first")
            if (
                native_only
                and "Requires=docker.service" in (ports.unit_root / unit).read_text().splitlines()
            ):
                raise ValueError("selected unit is Docker-managed; use the Docker command group")
            from vehicle_manager import deployment, vehicle_runtime

            if command == "status":
                return vehicle_runtime.status(unit, profile)
            if command == "start":
                installed = ports.unit_root / unit
                owned = vehicle_runtime.root(profile) / unit
                if not installed.is_symlink() or installed.resolve() != owned:
                    raise ValueError("start requires the selected project's installed unit link")
                vehicle_runtime.host_guard(unit, unit_root=ports.unit_root)
                runtime_root = deployment._runtime_root(profile)
                expected = deployment.render_service(
                    profile,
                    str(vehicle_runtime.root(profile).stat().st_uid),
                    container_root=runtime_root,
                )
                if (ports.unit_root / unit).read_text() != expected:
                    raise ValueError("service configuration changed; redeploy before start")
                properties = subprocess.run(
                    ["systemctl", "show", "-p", "ActiveState", unit],
                    check=True,
                    capture_output=True,
                    text=True,
                    timeout=10,
                ).stdout
                deployment.preflight(
                    profile,
                    runtime_root,
                    "validate" if "ActiveState=active" in properties.splitlines() else "stopped",
                )
            result = subprocess.run(
                ["systemctl", command, unit],
                check=False,
                timeout=60,
            ).returncode
            if command == "stop" and result == 0:
                deployment.preflight(profile, deployment._runtime_root(profile), "stopped")
            return result
        ports.pair(profile, cloud_url, name)
    except FileExistsError:
        message = (
            "Pairing skipped. Credential file already exists."
            if command in {"pair", "pair-preflight"}
            else "Deployment skipped. A destination file already exists."
        )
        print(message, file=sys.stderr)
        return 1
    except (
        OSError,
        ValueError,
        EOFError,
        KeyboardInterrupt,
        KeyError,
        subprocess.SubprocessError,
    ) as exc:
        message = (
            "Could not read a valid vehicle profile."
            if command not in {"pair", "pair-preflight"}
            else "Pairing failed. Check the profile, TLS URL and pairing code."
        )
        if command not in {"pair", "pair-preflight"} and type(exc) is ValueError:
            print(str(exc), file=sys.stderr)
        print(message, file=sys.stderr)
        if not explicit_profile:
            print(
                "Check <control-dir>/config.json (default: ~/senior-control/config.json).",
                file=sys.stderr,
            )
        return 1
    print("Device paired.")
    return 0
