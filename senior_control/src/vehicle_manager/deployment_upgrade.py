"""One-time stopped-instance import; no runtime compatibility entry point."""

from __future__ import annotations

import json
import os
import re
import shutil
import sqlite3
import tempfile
from contextlib import closing
from pathlib import Path
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from vehicle_manager.profile import VehicleProfile


def read_legacy(values: dict[str, Any], path: Path) -> tuple[dict[str, Any], dict[str, Any]]:
    # //Compatible: the actually connected vehicle.json owns the endpoint and vehicle fields.
    original = dict(values)
    source = path.parent / values["minimal_vehicle_config"]
    vehicle = json.loads(source.read_bytes())
    if not isinstance(vehicle, dict):
        raise ValueError("legacy vehicle configuration must be an object")
    clean = dict(values)
    for name in (
        "minimal_vehicle_config",
        "minimal_vehicle_lidar_overlay",
        "motion_profile",
        "safety_parameters",
        "navigation_reference",
        "navigation_parameters",
        "video",
        "socket",
        "credentials",
        "control_dir",
    ):
        clean.pop(name, None)
    if clean.get("database") in {None, "agent.db", str(path.parent / "agent.db")}:
        clean["database"] = "vehicle.db"
    clean["cloud_url"] = vehicle["agent_url"]
    for name in (
        "robot_id",
        "scan_topic",
        "twist_topic",
        "odom_topic",
        "scan_sectors",
        "driving",
        "driving_maximum",
        "mapping",
        "imu_calibration",
    ):
        if name in vehicle:
            clean[name] = vehicle[name]
    if "mapping" in clean:
        clean["mapping"] = dict(clean["mapping"])
        clean["mapping"].pop("storage_path", None)
        # An explicitly verified replacement executable can be set before deploy.
        clean["mapping"].update(values.get("mapping", {}))
    if "imu_calibration" in clean:
        clean["imu_calibration"] = dict(clean["imu_calibration"])
        clean["imu_calibration"].pop("output_path", None)
    clean["lidar_overlay"] = values.get("lidar_overlay", values["minimal_vehicle_lidar_overlay"])
    # //Compatible: only absent old setup uses the old wrapper's underlay default.
    clean.setdefault("ros_setup", "/opt/ros/humble/setup.bash")
    return clean, {"original": original, "source": str(source), "vehicle": vehicle}


def validate_assets(profile: VehicleProfile) -> None:
    """ROS installs may embed absolute prefixes: never move or depend on the old data root."""
    if profile._upgrade is None:
        return
    old_root = Path(profile._upgrade["source"]).resolve().parent
    assets = [profile.lidar_overlay, profile.ros_setup, profile.vendor_ros_setup]
    if profile.mapping and profile.mapping.get("native_executable"):
        assets.append(Path(profile.mapping["native_executable"]))
    if any(asset is not None and asset.resolve().is_relative_to(old_root) for asset in assets):
        raise ValueError(
            "verify an installed asset path outside the retired data root before upgrade"
        )


def configuration(profile: VehicleProfile) -> str:
    """Persist only operator fields; derived paths remain derived after a Docker remap."""
    if profile.database is None or profile.control_dir is None:
        raise ValueError("deployment requires a database and control directory")
    values = profile.model_dump(mode="json", exclude_none=True)
    for key in (
        "control_dir",
        "credentials",
        "socket",
        "motion_profile",
        "safety_parameters",
        "navigation_reference",
        "navigation_parameters",
        "video",
    ):
        values.pop(key, None)
    values["database"] = str(profile.database.relative_to(profile.control_dir))
    return json.dumps(values, indent=2) + "\n"


def stage_database(profile: VehicleProfile) -> Path:
    """Build a disposable DB under control; an import failure never changes the installed DB."""
    from minimal_vehicle.data_import import import_legacy
    from minimal_vehicle.database import Database

    upgrade = profile._upgrade
    if upgrade is None or profile.database is None or profile.control_dir is None:
        raise ValueError("legacy import requires upgrade data, database and control directory")
    validate_assets(profile)
    fd, name = tempfile.mkstemp(prefix=".vehicle-import-", dir=profile.control_dir)
    os.close(fd)
    staged = Path(name)
    try:
        if profile.database.exists():
            with closing(sqlite3.connect(profile.database.as_uri() + "?mode=ro", uri=True)) as src:
                with closing(sqlite3.connect(staged)) as target:
                    src.backup(target)
        database = Database(staged)
        source = Path(upgrade["source"])
        vehicle = upgrade["vehicle"]
        options = vehicle.get("imu_calibration", {})
        calibration = source.parent / options.get(
            "output_path", source.name + ".imu-calibration.json"
        )
        import_legacy(
            database,
            robot_id=profile.robot_id,
            source_topic=options.get("raw_topic", "/imu/data_raw"),
            maps=source.parent / vehicle["mapping"]["storage_path"] / "maps.sqlite3"
            if "mapping" in vehicle
            else None,
            driving=source.parent
            / vehicle.get("driving_settings_path", source.name + ".driving.json"),
            calibration=calibration if "imu_calibration" in vehicle else None,
            jobs=Path(str(calibration.resolve()) + ".jobs.json")
            if "imu_calibration" in vehicle
            else None,
        )
        return staged
    except sqlite3.Error:
        staged.unlink(missing_ok=True)
        raise ValueError(
            "legacy data import failed; installed config and database are unchanged"
        ) from None
    except BaseException:
        staged.unlink(missing_ok=True)
        raise


def old_paths(profile: VehicleProfile) -> tuple[Path, Path]:
    # //Compatible: exact pre-upgrade unit recognition only, never executed.
    if profile._upgrade is None or profile.control_dir is None:
        raise ValueError("legacy paths require upgrade data and control directory")
    old = profile._upgrade["original"]
    control = Path(profile._upgrade["source"])
    original_config = profile.control_dir / "config.json"
    overlay = original_config.parent / old["minimal_vehicle_lidar_overlay"]
    return control, overlay


def old_arguments(profile: VehicleProfile) -> list[str]:
    """//Compatible: reproduce historical arguments for byte-exact recognition only."""
    from vehicle_manager.vehicle_runtime import arguments

    config, overlay = old_paths(profile)
    result = arguments(profile)
    result[result.index("--config") + 1] = str(config)
    result[result.index("--lidar-overlay") + 1] = str(overlay)
    result[result.index("--ros-setup") + 1] = "/opt/ros/humble/setup.bash"
    return result


def old_writable_directories(profile: VehicleProfile) -> list[Path]:
    """//Compatible: reproduce historical write paths without opening their data files."""
    if profile._upgrade is None or profile.control_dir is None:
        raise ValueError("legacy paths require upgrade data and control directory")
    config, _ = old_paths(profile)
    value = profile._upgrade["vehicle"]
    directories = {profile.control_dir, config.parent}
    directories.add(
        (config.parent / value.get("driving_settings_path", config.name + ".driving.json")).parent
    )
    if "mapping" in value:
        directories.add(config.parent / value["mapping"]["storage_path"])
    if "imu_calibration" in value:
        directories.add(
            (
                config.parent
                / value["imu_calibration"].get("output_path", config.name + ".imu-calibration.json")
            ).parent
        )
    return sorted(directories)


# //Compatible: byte-exact historical renderer; recognition only.
def previous_service(
    profile: VehicleProfile,
    user: str,
    *,
    container_root: Path | None,
    docker_executable: str | None = None,
    start_container: bool = False,
) -> str:
    from vehicle_manager import deployment
    from vehicle_manager.vehicle_runtime import root

    _project = deployment._project
    _path_text = deployment._path_text
    _argument = deployment._argument
    _command = deployment._command
    runtime_profile = deployment.runtime_profile

    project = _project(profile)
    env_file = root(profile) / "agent.env"
    runtime = runtime_profile(profile, container_root or root(profile))
    config, overlay = old_paths(runtime)
    for path in (config, overlay, runtime.credentials, project):
        _path_text(path)
    domain = runtime.ros_domain if runtime.ros_domain is not None else 0
    if type(domain) is not int or not 0 <= domain <= 232:
        raise ValueError("ros_domain must be in 0..232")
    python = str(project / ".venv/bin/python")
    scripts = project / "deploy"
    run = old_arguments(runtime)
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
            + " ".join(_argument(path) for path in old_writable_directories(runtime))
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


def recognize(
    profile: VehicleProfile,
    root: Path,
    unit: str,
    env: str,
    contents: str,
    runtime_root: Path,
    docker_executable: str | None,
) -> bool:
    """//Compatible: identify exact historical artifacts before any import or replacement."""
    from vehicle_manager.deployment import (
        _legacy_environment,
        _legacy_render_service,
        render_service,
    )

    previous = (root / unit).read_bytes()
    known = [contents.encode()]
    # //Compatible: only the complete rendered old plan can establish ownership.
    recognition_profile = profile.model_copy(
        update={"project_dir": profile._previous_project_dir or profile.project_dir}
    )
    known.append(
        render_service(
            recognition_profile,
            str(root.stat().st_uid),
            container_root=runtime_root,
            docker_executable=docker_executable,
        ).encode()
    )
    if profile._upgrade is not None:
        recognition_profile = recognition_profile.model_copy(
            update={"cloud_url": profile._upgrade["original"].get("cloud_url")}
        )
        known.append(
            previous_service(
                recognition_profile,
                str(root.stat().st_uid),
                container_root=runtime_root,
                docker_executable=docker_executable,
            ).encode()
        )
    if profile.control_dir is not None:
        known.extend(
            _legacy_render_service(
                recognition_profile,
                str(root.stat().st_uid),
                container_root=runtime_root,
                start_container=start,
                docker_executable=docker_executable,
            ).encode()
            for start in (False, True)
        )
    if previous not in known:
        raise ValueError("unit contents are not an exact known owned deployment")
    old_environment = (root / "agent.env").read_bytes()
    expected_environment = env
    if b"senior_robot.service_runtime" in previous:
        expected_environment = _legacy_environment(recognition_profile, runtime_root)
    elif profile._upgrade is not None:
        expected_environment = (
            "# Managed by senior-robot minimal vehicle deployment\n"
            "PYTHONDONTWRITEBYTECODE=1\nPYTHONUNBUFFERED=1\n"
        )
    if old_environment != expected_environment.encode():
        raise ValueError("environment is not an exact known owned deployment")
    legacy = b"senior_robot.service_runtime" in previous
    if profile._upgrade is not None and not legacy:
        old_runtime = Path(profile._upgrade["source"]).parent / ".runtime"
        if not old_runtime.is_dir():
            raise ValueError("external owner has no durable shutdown receipt")
    return legacy
