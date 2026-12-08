"""Host systemd deployment using a single private data directory."""

from __future__ import annotations

import json
import os
import re
import shutil
import stat
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path
from typing import TYPE_CHECKING
from urllib.parse import urlsplit

from pydantic import TypeAdapter

from vehicle_core.operator_messages import DockerInspection, DockerMount
from vehicle_manager.platform_ports import DeploymentPorts

if TYPE_CHECKING:
    from vehicle_manager.profile import VehicleProfile


def private_directory(root: Path) -> None:
    info = root.lstat()
    if not root.is_absolute() or root.resolve() != root or not stat.S_ISDIR(info.st_mode):
        raise ValueError("control directory must be an absolute, non-symlink directory")
    if info.st_mode & 0o077:
        raise ValueError("control directory must be private (chmod 700)")


def container_directory(root: Path, mounts: object) -> Path:
    decoded = TypeAdapter(list[DockerMount]).validate_python(mounts)
    candidates = []
    for mount in decoded:
        if mount.kind != "bind":
            continue
        if mount.source is None or mount.destination is None:
            raise ValueError("invalid Docker bind mount")
        source = Path(mount.source)
        if root.is_relative_to(source):
            candidates.append((len(source.parts), mount, root.relative_to(source)))
    if not candidates:
        raise ValueError("control directory needs an existing Docker bind mount")
    _, selected, suffix = max(candidates, key=lambda item: item[0])
    if selected.writable is not True:
        raise ValueError("control directory bind mount must be writable")
    assert selected.destination is not None
    return Path(selected.destination) / suffix


def inspect_container(name: str) -> DockerInspection:
    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]{0,127}", name):
        raise ValueError("invalid container name")
    result = subprocess.run(
        ["docker", "inspect", name], check=True, capture_output=True, text=True, timeout=10
    )
    items = json.loads(result.stdout)
    if not isinstance(items, list) or len(items) != 1 or not isinstance(items[0], dict):
        raise ValueError("invalid Docker container inspection")
    return DockerInspection.model_validate(items[0])


def _path_text(path: Path) -> str:
    value = str(path)
    if not path.is_absolute() or any(c in value for c in "\n\r\0\"'\\"):
        raise ValueError("paths must be absolute and single-line")
    return value


def _argument(value: str | Path, *, command: bool = False) -> str:
    text = str(value)
    if any(c in text for c in "\n\r\0"):
        raise ValueError("invalid service argument")
    text = text.replace("%", "%%")
    if command:
        text = text.replace("$", "$$")
    if re.fullmatch(r"[a-zA-Z0-9_./:=@-]+", text):
        return text
    return '"' + text.replace("\\", "\\\\").replace('"', '\\"') + '"'


def _command(arguments: list[str]) -> str:
    return " ".join(_argument(value, command=True) for value in arguments)


def _project(profile: VehicleProfile) -> Path:
    if profile.project_dir is None:
        raise ValueError("project_dir must identify the installed project in its runtime")
    _path_text(profile.project_dir)
    return profile.project_dir


def _legacy_environment(profile: VehicleProfile, runtime_root: Path) -> str:
    cloud = urlsplit(profile.cloud_url or "")
    if cloud.scheme != "wss" or not cloud.hostname or cloud.username or cloud.password:
        raise ValueError("cloud_url must use authenticated TLS")
    if any(c in (profile.cloud_url or "") for c in "\n\r\0"):
        raise ValueError("cloud_url must be single-line")
    values = {
        "SENIOR_CREDENTIALS_FILE": _path_text(runtime_root / "device.json"),
        "SENIOR_DATABASE_PATH": _path_text(runtime_root / "agent.db"),
        "SENIOR_AGENT_SOCKET": _path_text(runtime_root / "agent.sock"),
        "SENIOR_CLOUD_URL": profile.cloud_url,
    }
    return "".join(f"{key}={value}\n" for key, value in values.items())


# //Compatible: exact old unit recognition only; never used to deploy or start a runtime.
def _legacy_render_service(
    profile: VehicleProfile,
    user: str,
    *,
    container_root: Path | None,
    docker_executable: str | None = None,
    start_container: bool = True,
) -> str:
    assert profile.control_dir is not None
    root = profile.control_dir
    project = _project(profile)
    python = project / ".venv/bin/python"
    env_file = root / "agent.env"
    lines = ["[Unit]", "Description=Senior Control robot agent", "After=network-online.target"]
    lines += [
        "Wants=network-online.target",
        f"ConditionPathExists={_argument(env_file)}",
        "",
        "[Service]",
        "Type=simple",
    ]
    if profile.container is not None:
        if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]{0,127}", profile.container):
            raise ValueError("invalid container name")
        assert container_root is not None
        docker = docker_executable or shutil.which("docker") or "/usr/bin/docker"
        lines.insert(2, "Requires=docker.service")
        lines[3] = "After=docker.service network-online.target"
        lines.append("User=root")
        # //Compatible: original Python deploy keeps its existing container startup.
        # The Shell CLI explicitly requires an already-running shared container.
        if start_container:
            lines.append("ExecStartPre=" + _command([docker, "start", profile.container]))
        run = [
            docker,
            "exec",
            "--env-file",
            str(env_file),
            "--workdir",
            str(project),
            profile.container,
            str(python),
            "-m",
            "senior_robot.service_runtime",
            "run",
            "--control-dir",
            str(container_root),
        ]
        stop = [
            docker,
            "exec",
            profile.container,
            str(python),
            "-m",
            "senior_robot.service_runtime",
            "stop",
            "--control-dir",
            str(container_root),
        ]
        lines += [
            "ExecStart=" + _command(run),
            "ExecStop=" + _command(stop),
        ]
    else:
        lines += [
            f"User={user}",
            f"WorkingDirectory={_argument(project)}",
            f"EnvironmentFile={_argument(env_file)}",
            "ExecStart="
            + _command(
                [
                    str(python),
                    "-m",
                    "senior_robot.service_runtime",
                    "run",
                    "--control-dir",
                    str(root),
                ]
            ),
            "KillMode=mixed",
        ]
    lines += [
        "Restart=on-failure",
        "RestartPreventExitStatus=78",
        "RestartSec=5",
        "TimeoutStopSec=30",
        "UMask=0077",
        "NoNewPrivileges=true",
        "ProtectSystem=strict",
        "ProtectHome=read-only",
        f"ReadWritePaths={_argument(root)}",
        "",
        "[Install]",
        "WantedBy=multi-user.target",
        "",
    ]
    return "\n".join(lines)


def environment(profile: VehicleProfile, runtime_root: Path) -> str:
    # No token or obsolete agent database/socket wiring.
    return (
        "# Managed by senior-robot minimal vehicle deployment\n"
        "PYTHONDONTWRITEBYTECODE=1\nPYTHONUNBUFFERED=1\n"
    )


def runtime_profile(profile: VehicleProfile, runtime_root: Path) -> VehicleProfile:
    if profile.control_dir is None or runtime_root == profile.control_dir:
        return profile
    return profile.model_copy(
        update={
            "control_dir": runtime_root,
            "credentials": runtime_root / "device.json",
        }
    )


def render_service(
    profile: VehicleProfile,
    user: str,
    *,
    container_root: Path | None,
    docker_executable: str | None = None,
    start_container: bool = False,
) -> str:
    from vehicle_manager import minimal_runtime

    project = _project(profile)
    env_file = minimal_runtime.root(profile) / "agent.env"
    runtime = runtime_profile(profile, container_root or minimal_runtime.root(profile))
    config, overlay = minimal_runtime.paths(runtime)
    for path in (config, overlay, runtime.credentials, project):
        _path_text(path)
    domain = runtime.ros_domain if runtime.ros_domain is not None else 0
    if type(domain) is not int or not 0 <= domain <= 232:
        raise ValueError("ros_domain must be in 0..232")
    python = str(project / ".venv/bin/python")
    scripts = project / "deploy"
    run = minimal_runtime.arguments(runtime)
    stop = [
        python,
        "-B",
        str(scripts / "vehicle-supervise.py"),
        "stop",
        "--live-dir",
        str(config.parent),
    ]
    lines = [
        "# Managed by senior-robot minimal vehicle deployment",
        "[Unit]",
        "Description=Senior minimal vehicle",
        "After=network-online.target senior-minimal-vehicle.service",
        "Wants=network-online.target",
        f"ConditionPathExists={_argument(env_file)}",
        "Conflicts=senior-minimal-vehicle.service",
        "",
        "[Service]",
        "Type=simple",
    ]
    if profile.container:
        if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]{0,127}", profile.container):
            raise ValueError("invalid container name")
        docker = docker_executable or shutil.which("docker") or "/usr/bin/docker"
        lines.insert(2, "Requires=docker.service")
        lines.insert(3, "After=docker.service")
        lines.append("User=root")
        run = [docker, "exec", "--env-file", str(env_file), profile.container, *run]
        stop = [docker, "exec", profile.container, *stop]
    else:
        lines += [f"User={user}", f"WorkingDirectory={_argument(project)}", "KillMode=mixed"]
        lines.append(f"EnvironmentFile={_argument(env_file)}")
        lines += ["ProtectSystem=strict", "ProtectHome=read-only"]
        lines += [
            "ReadWritePaths="
            + " ".join(_argument(path) for path in minimal_runtime.writable_directories(runtime))
        ]
    lines += [
        "ExecStart=" + _command(run),
        "ExecStop=" + _command(stop),
        "TimeoutStopSec=55",
        "UMask=0077",
        "NoNewPrivileges=true",
        "",
        "[Install]",
        "WantedBy=multi-user.target",
        "",
    ]
    return "\n".join(lines)


def _runtime_root(profile: VehicleProfile) -> Path:
    from vehicle_manager.minimal_runtime import root

    if profile.container is None:
        return root(profile)
    inspection = DockerInspection.model_validate(inspect_container(profile.container))
    if inspection.state is None or not inspection.state.running:
        raise ValueError("container must already be running")
    return container_directory(root(profile), inspection.mounts)


def _validate_paths(profile: VehicleProfile, runtime_root: Path, *, max_path: int) -> None:
    from vehicle_manager import minimal_runtime

    _project(profile)
    _path_text(minimal_runtime.root(profile))
    runtime = runtime_profile(profile, runtime_root)
    for path in (*minimal_runtime.paths(runtime), runtime.credentials):
        _path_text(path)


def preflight(profile: VehicleProfile, runtime_root: Path, action: str) -> None:
    from vehicle_manager import minimal_runtime

    runtime = runtime_profile(profile, runtime_root)
    if profile.container:
        result = subprocess.run(
            [
                "docker",
                "exec",
                "-i",
                profile.container,
                str(_project(profile) / ".venv/bin/python"),
                "-B",
                "-m",
                "vehicle_manager.minimal_runtime",
                action,
            ],
            input=runtime.model_dump_json(),
            capture_output=True,
            text=True,
            timeout=20,
        )
        if result.returncode:
            raise ValueError("container minimal runtime preflight failed")
    else:
        minimal_runtime.validate(runtime)
        if action in {"stopped", "legacy-stopped"}:
            minimal_runtime.stopped(runtime, require_legacy=action == "legacy-stopped")
        elif action == "check":
            minimal_runtime.check_environment(runtime)


def deploy(profile: VehicleProfile, unit: str, *, dry_run: bool, ports: DeploymentPorts) -> int:
    from vehicle_manager import minimal_runtime

    if profile.kind != "real" or profile.control_dir is None:
        raise ValueError("real vehicle deployment requires --control-dir")
    root = minimal_runtime.root(profile)
    runtime_root = _runtime_root(profile)
    _validate_paths(profile, runtime_root, max_path=ports.max_path)
    contents = render_service(profile, str(root.stat().st_uid), container_root=runtime_root)
    unit_file = root / unit
    if dry_run:
        preflight(profile, runtime_root, "validate")
        print(f"Environment: {root / 'agent.env'}")
        print(f"Service: {unit_file} (linked by systemd on the host)")
        print(f"Runtime data directory: {runtime_root}")
        print("Upgrade requires owned artifacts and confirmed shutdown; no service is started.")
        print(contents)
        return 0
    if sys.platform != "linux" or os.geteuid() != 0:
        raise ValueError("deployment requires root on the Linux systemd host")
    private_directory(root)
    preflight(profile, runtime_root, "check")
    link = ports.unit_root / unit
    existing = os.path.lexists(link)
    if existing and (not link.is_symlink() or link.resolve() != unit_file):
        raise ValueError("installed service is not the selected project's owned link")
    if not existing and (os.path.lexists(unit_file) or os.path.lexists(root / "agent.env")):
        raise ValueError("unlinked deployment artifacts require recovery before deployment")
    minimal_runtime.host_guard(unit, replacing=existing, unit_root=ports.unit_root)
    preflight(profile, runtime_root, "stopped")
    if profile.container is None and not os.access(_project(profile) / ".venv/bin/python", os.X_OK):
        raise ValueError("project .venv/bin/python is unavailable")
    written = []
    linked = False
    try:
        written = install_artifacts(
            root,
            unit,
            environment(profile, runtime_root),
            contents,
            install_once=ports.install_once,
            profile=profile,
            runtime_root=runtime_root,
            confirm_stopped=lambda legacy: preflight(
                profile, runtime_root, "legacy-stopped" if legacy else "stopped"
            ),
        )
        if not existing:
            subprocess.run(["systemctl", "link", str(unit_file)], check=True, timeout=10)
            linked = True
        subprocess.run(["systemctl", "daemon-reload"], check=True, timeout=10)
    except BaseException:
        if linked and link.is_symlink() and link.resolve() == unit_file:
            link.unlink()
        rollback_artifacts(written)
        raise
    print(f"Deployed {unit}. Start explicitly with the same senior-robot selection.")
    return 0


def doctor(profile: VehicleProfile, *, ports: DeploymentPorts) -> int:
    from vehicle_manager import minimal_runtime

    try:
        private_directory(minimal_runtime.root(profile))
        preflight(profile, _runtime_root(profile), "check")
    except (OSError, ValueError, subprocess.SubprocessError):
        print("Minimal runtime preflight failed; check explicit config, overlay and pairing.")
        return 1
    print("Configuration, overlay and paired identity verified; hardware and cloud unverified.")
    return 0


def install_artifacts(
    root: Path,
    unit: str,
    env: str,
    contents: str,
    *,
    install_once: Callable[[Path, str, int], None],
    profile: VehicleProfile | None = None,
    runtime_root: Path | None = None,
    docker_executable: str | None = None,
    confirm_stopped: Callable[[bool], None] | None = None,
) -> list[Path]:
    """Replace only exact owned plans, retaining durable previous files for review."""
    from vehicle_manager import minimal_runtime

    files = [(root / "agent.env", env, 0o600), (root / unit, contents, 0o644)]
    exists = [os.path.lexists(file) for file, _, _ in files]
    if any(exists):
        if not all(exists) or profile is None:
            raise ValueError("incomplete/unowned deployment artifacts")
        for file, _, mode in files:
            info = file.lstat()
            if (
                not stat.S_ISREG(info.st_mode)
                or info.st_uid not in {0, root.stat().st_uid}
                or stat.S_IMODE(info.st_mode) != mode
            ):
                raise ValueError("deployment artifact owner/type/mode changed")
            if os.path.lexists(file.with_name(file.name + ".previous")):
                raise ValueError("previous deployment evidence exists; review/archive before retry")
        runtime_root = runtime_root or root
        previous = (root / unit).read_text()
        known = [contents]
        if profile.control_dir is not None:
            known.extend(
                _legacy_render_service(
                    profile,
                    str(root.stat().st_uid),
                    container_root=runtime_root,
                    start_container=start,
                    docker_executable=docker_executable,
                )
                for start in (False, True)
            )
        if previous not in known:
            raise ValueError("unit contents are not an exact known owned deployment")
        old_environment = (root / "agent.env").read_text()
        expected_environment = env
        if "senior_robot.service_runtime" in previous:
            expected_environment = _legacy_environment(profile, runtime_root)
        if old_environment != expected_environment:
            raise ValueError("environment is not an exact known owned deployment")
        legacy = "senior_robot.service_runtime" in previous
        if confirm_stopped is not None:
            confirm_stopped(legacy)
        else:
            minimal_runtime.stopped(runtime_profile(profile, runtime_root), require_legacy=legacy)
    written = []
    backed_up = []
    try:
        for file, data, mode in files:
            if file.exists():
                backup = file.with_name(file.name + ".previous")
                os.link(file, backup)
                backed_up.append(file)
                file.unlink()
            install_once(file, data, mode)
            written.append(file)
            os.chown(file, root.stat().st_uid, root.stat().st_gid)
    except BaseException:
        rollback_artifacts(written)
        for file in backed_up:
            if not os.path.lexists(file):
                os.link(file.with_name(file.name + ".previous"), file)
        raise
    return written


def rollback_artifacts(files: list[Path]) -> None:
    for file in reversed(files):
        file.unlink()
        backup = file.with_name(file.name + ".previous")
        if backup.exists():
            os.link(backup, file)
