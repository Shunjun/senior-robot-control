"""Startup-owned, shared planner/controller parameter overlay and run binding."""

import json
import math
import os
import secrets
from pathlib import Path

import yaml


def _package_share() -> Path:
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("senior_navigation"))


def _resolve_resources(data: dict, base: Path, package_share: Path | None) -> None:
    """Resolve file parameters before either launch or DedicatedController consumes them."""
    defaults = {
        "lattice_filepath": ("lattice_diff.json", "config"),
        "default_nav_to_pose_bt_xml": ("navigate.xml", "behavior_trees"),
        "default_nav_through_poses_bt_xml": ("navigate_through_poses.xml", "behavior_trees"),
    }

    def visit(node: dict) -> None:
        nonlocal package_share
        for key, value in node.items():
            if isinstance(value, dict):
                visit(value)
            elif key in defaults and isinstance(value, str) and value:
                path = Path(value)
                if path.is_absolute():
                    continue
                filename, directory = defaults[key]
                if value == filename:
                    if package_share is None:
                        package_share = _package_share()
                    node[key] = str((package_share / directory / filename).resolve(strict=True))
                else:
                    node[key] = str((base.parent / path).resolve())

    visit(data)


def prepare_navigation_parameters(
    base: Path,
    *,
    output: Path,
    mode: str,
    contract_directory: Path,
    run_nonce: str,
    host_boot_id: str,
    global_instance: str,
    local_instance: str,
    package_share: Path | None = None,
    navigation_frames: dict[str, str] | None = None,
    odometry_topic: str | None = None,
) -> Path:
    if mode not in ("static", "live") or not contract_directory.is_absolute():
        raise ValueError("navigation mode/private contract directory required")
    data = yaml.safe_load(base.read_text())
    _resolve_resources(data, base.resolve(), package_share)
    contract = dict(
        mode=mode,
        contract_directory=str(contract_directory),
        run_nonce=run_nonce,
        host_boot_id=host_boot_id,
        global_instance_permit=global_instance,
        local_instance_permit=local_instance,
    )
    if navigation_frames is not None:
        if set(navigation_frames) != {"odom_frame", "base_frame", "lidar_frame"} or any(
            not isinstance(value, str) or not value or value != value.strip()
            for value in navigation_frames.values()
        ):
            raise ValueError("navigation startup requires explicit frame identities")
        contract["mapping_frames"] = dict(navigation_frames)
        for role in ("global", "local"):
            params = data[role + "_costmap"][role + "_costmap"]["ros__parameters"]
            params["robot_base_frame"] = navigation_frames["base_frame"]
            if role == "local":
                params["global_frame"] = navigation_frames["odom_frame"]
        data["bt_navigator"]["ros__parameters"]["robot_base_frame"] = navigation_frames[
            "base_frame"
        ]
    if odometry_topic is not None:
        for node in ("bt_navigator", "controller_server"):
            data[node]["ros__parameters"]["odom_topic"] = odometry_topic
    data.setdefault("/**", {}).setdefault("ros__parameters", {})["navigation_contract"] = contract
    for role in ("global", "local"):
        params = data[role + "_costmap"][role + "_costmap"]["ros__parameters"]
        if mode == "live":
            params["plugins"] = ["static_layer", "current_scan_layer", "inflation_layer"]
            params.pop("obstacle_layer", None)
            # //Compatible: Humble StaticLayer reads use_maximum on the costmap node.
            params["use_maximum"] = False
            static = params.setdefault("static_layer", {})
            static.setdefault("plugin", "nav2_costmap_2d::StaticLayer")
            static.setdefault("map_subscribe_transient_local", True)
            static.pop("use_maximum", None)
            params["current_scan_layer"] = dict(
                plugin="senior_navigation::CurrentScanLayer",
                enabled=True,
                mode=mode,
                contract_directory=str(contract_directory),
                run_nonce=run_nonce,
                host_boot_id=host_boot_id,
                role=role,
                master_frame=params["global_frame"],
                role_instance_permit=global_instance if role == "global" else local_instance,
            )
            params["update_frequency"] = max(5.0, params.get("update_frequency", 0.0))
        else:
            if "current_scan_layer" not in params.get("plugins", []):
                continue
            # Restore the baseline static inputs when the installed default is live.
            # An operator's existing static layer stack is otherwise preserved above.
            params["plugins"] = (["static_layer"] if role == "global" else []) + [
                "obstacle_layer",
                "inflation_layer",
            ]
            params.pop("current_scan_layer", None)
            if role == "local":
                params.pop("static_layer", None)
            params.setdefault(
                "obstacle_layer",
                dict(
                    plugin="nav2_costmap_2d::ObstacleLayer",
                    enabled=True,
                    observation_sources="scan",
                    scan=dict(
                        topic="/scan",
                        max_obstacle_height=2.0,
                        clearing=True,
                        marking=True,
                        data_type="LaserScan",
                        raytrace_max_range=3.0,
                        raytrace_min_range=0.0,
                        obstacle_max_range=2.5,
                        obstacle_min_range=0.0,
                        inf_is_valid=False,
                    ),
                ),
            )
    return _write_parameters(data, output)


def _write_parameters(data: dict, output: Path) -> Path:
    temporary = output.with_suffix(".tmp")
    fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, "w") as stream:
        yaml.safe_dump(data, stream, sort_keys=False)
    os.replace(temporary, output)
    return output


def read_navigation_contract(path: Path) -> dict | None:
    data = yaml.safe_load(path.read_text()) or {}
    return data.get("/**", {}).get("ros__parameters", {}).get("navigation_contract")


def rotate_role_permit(path: Path, role: str) -> str:
    """Called by the actual spawning owner, never by the costmap plugin."""
    contract = read_navigation_contract(path)
    if contract is None:
        return ""
    permit = secrets.token_hex(16)
    # Receipt deletion is performed before the process is spawned with the new permit.
    receipt = Path(contract["contract_directory"]) / (role + "-coverage.json")
    receipt.unlink(missing_ok=True)
    data = yaml.safe_load(path.read_text())
    data["/**"]["ros__parameters"]["navigation_contract"][role + "_instance_permit"] = permit
    params = data[role + "_costmap"][role + "_costmap"]["ros__parameters"]
    if "current_scan_layer" in params:
        params["current_scan_layer"]["role_instance_permit"] = permit
    temporary = path.with_suffix(".tmp")
    fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, "w") as stream:
        yaml.safe_dump(data, stream, sort_keys=False)
    os.replace(temporary, path)
    return permit


async def request_live_handoff(contract: dict):
    """Only the original simulator launch owns this private lifecycle endpoint."""
    import asyncio

    endpoint = contract.get("handoff_socket")
    if not endpoint:
        raise RuntimeError(
            "live navigation handoff incomplete: "
            "external static localization owner has no control handle"
        )
    reader, writer = await asyncio.open_unix_connection(endpoint, limit=8192)
    try:
        writer.write(
            (
                json.dumps(dict(command="prepare_live", run_nonce=contract["run_nonce"])) + "\n"
            ).encode()
        )
        await writer.drain()
        row = json.loads(await asyncio.wait_for(reader.readline(), 25))
        if row.get("ok") is not True:
            raise RuntimeError(row.get("error", "live navigation handoff incomplete"))
        contract.update(row["contract"])
    finally:
        writer.close()
        await writer.wait_closed()


def vehicle_velocity_topic(run: str) -> str:
    if len(run) != 32 or any(c not in "0123456789abcdef" for c in run):
        raise ValueError("invalid vehicle run id")
    return f"/minimal_vehicle/nav2/run_{run}/cmd_vel"


def prepare_vehicle_parameters(
    output: Path,
    *,
    map_topic: str,
    scan_topic: str,
    odom_topic: str,
    map_frame: str,
    odom_frame: str,
    base_frame: str,
    footprint: str,
    velocity_topic: str = "",
    command_timeout: float = 0.0,
) -> Path:
    """Full maps and native LaserScan layers, without legacy process contracts."""
    share = _package_share()
    base = share / "config/nav2.yaml"
    data = yaml.safe_load(base.read_text())
    _resolve_resources(data, base, share)
    data.pop("navigation_adapter")
    terrain = bool(os.environ.get("SENIOR_TERRAIN_SWEEP"))
    if terrain:

        def calibration(key):
            try:
                value = float(os.environ.get(key, ""))
            except ValueError:
                return 0.0
            return value if math.isfinite(value) and value > 0 else 0.0

        controller = data["controller_server"]["ros__parameters"]["FollowPath"]
        controller.update(
            plugin="senior_navigation::TerrainController",
            checked_topic=velocity_topic + "/checked",
            command_timeout=command_timeout,
            linear_brake=calibration("SENIOR_TERRAIN_BRAKE_MPS2"),
            angular_brake=calibration("SENIOR_TERRAIN_YAW_BRAKE_RPS2"),
        )
    for name, frame in (("global_costmap", map_frame), ("local_costmap", odom_frame)):
        params = data[name][name]["ros__parameters"]
        params.update(
            global_frame=frame,
            robot_base_frame=base_frame,
            footprint=footprint,
            footprint_padding=0.0,
            plugins=["static_layer", "obstacle_layer", "inflation_layer"],
            map_topic=map_topic,
        )
        params.pop("current_scan_layer")
        params["static_layer"].update(
            map_topic=map_topic,
            map_subscribe_transient_local=True,
            subscribe_to_updates=False,
        )
        if terrain:
            # Keep the original rolling resolution. TerrainLayer checks the
            # entire transformed cell against the fine static grid.
            if name == "global_costmap":
                params["resolution"] = 0.03
            params["obstacle_layer"] = dict(
                plugin="senior_navigation::TerrainLayer",
                scan_topic="/terrain/risk",
                body=base_frame,
                map_frame=map_frame,
                obstacle_max_range=params["obstacle_layer"]["scan"]["obstacle_max_range"],
            )
            continue
        obstacle = params["obstacle_layer"]
        obstacle["plugin"] = "senior_navigation::BodyScanLayer"
        # A virtual body origin cannot supply physical clearing rays.
        obstacle["scan"].update(
            topic=scan_topic,
            marking=True,
            clearing=False,
            inf_is_valid=False,
            observation_persistence=0.0,
        )
    data["bt_navigator"]["ros__parameters"].update(
        global_frame=map_frame,
        robot_base_frame=base_frame,
        odom_topic=odom_topic,
    )
    data["controller_server"]["ros__parameters"]["odom_topic"] = odom_topic
    return _write_parameters(data, output)
