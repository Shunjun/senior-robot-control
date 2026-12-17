"""Original operator profile and unified-directory path rules."""

import json
from pathlib import Path
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, PrivateAttr
from senior_contracts.snapshot import VehicleDimensions


class VehicleProfile(BaseModel):
    model_config = ConfigDict(extra="forbid", hide_input_in_errors=True)
    kind: Literal["real", "simulation"]
    credentials: Path
    ros_setup: Path | None = None
    vendor_ros_setup: Path = Path("/home/wheeltec/wheeltec_ros2/install/setup.bash")
    database: Path | None = None
    socket: Path | None = None
    cloud_url: str | None = None
    ros_domain: int | None = None
    motion_profile: Path | None = None
    safety_parameters: Path | None = None
    navigation_reference: Path | None = None
    navigation_parameters: Path | None = None
    video: bool = False
    control_dir: Path | None = None
    project_dir: Path | None = None
    container: str | None = None
    lidar_overlay: Path | None = None
    car_mode: str | None = None
    camera_enabled: bool | None = None
    camera_depth_enabled: bool | None = None
    robot_id: str | None = None
    scan_topic: str | None = None
    twist_topic: str | None = None
    odom_topic: str | None = None
    scan_sectors: dict[str, Any] | None = None
    # //Compatible: legacy profiles have no measured dimensions.
    vehicle_dimensions: VehicleDimensions | None = None
    driving: dict[str, Any] | None = None
    driving_maximum: dict[str, Any] | None = None
    mapping: dict[str, Any] | None = None
    imu_calibration: dict[str, Any] | None = None
    _upgrade: dict[str, Any] | None = PrivateAttr(default=None)
    _previous_project_dir: Path | None = PrivateAttr(default=None)


def load_profile(path: Path, *, control_dir: Path | None = None) -> VehicleProfile:
    values = json.loads(path.read_bytes())
    if not isinstance(values, dict):
        raise ValueError("profile must be an object")
    # //Compatible: disposable recognition input, never a runtime or persisted field.
    previous_project = values.pop("previous_project_dir", None)
    if previous_project is not None:
        if (
            values.get("kind") != "real"
            or not isinstance(previous_project, str)
            or not Path(previous_project).is_absolute()
            or any(char in previous_project for char in "\n\r\0\"'\\")
        ):
            raise ValueError("previous_project_dir must be an absolute project root")
        previous_project = Path(previous_project)
    upgrade = None
    if values.get("kind") == "real" and "minimal_vehicle_config" in values:
        from vehicle_manager.deployment_upgrade import read_legacy

        values, upgrade = read_legacy(values, path)
    if control_dir is None and path.name == "config.json":
        candidate = path.parent.absolute()
        if "credentials" not in values or values.get("credentials") == str(
            candidate / "device.json"
        ):
            control_dir = candidate
    if control_dir is not None:
        if not control_dir.is_absolute():
            raise ValueError("control directory must be absolute")
        paths = {
            "control_dir": control_dir,
            "credentials": control_dir / "device.json",
            "socket": control_dir / "agent.sock",
        }
        if values.get("kind") == "simulation":
            paths["database"] = control_dir / "agent.db"
        for name, value in paths.items():
            if name in values:
                if not isinstance(values[name], (str, Path)) or Path(values[name]) != value:
                    raise ValueError("data paths must stay in the control directory")
            values[name] = value
        if values.get("kind") == "real":
            selected = Path(values.get("database", "vehicle.db"))
            database = control_dir / selected
            if (
                not database.resolve().is_relative_to(control_dir)
                or database.resolve() == control_dir
                or database.name in {"agent.db", "config.json", "device.json", "agent.env"}
                or database.is_symlink()
            ):
                raise ValueError("vehicle database must stay in the control directory")
            values["database"] = database
            obsolete = {
                "motion_profile",
                "safety_parameters",
                "navigation_reference",
                "navigation_parameters",
                "video",
            }
            if obsolete.intersection(values):
                raise ValueError("obsolete real runtime fields must be removed")
        elif values.get("project_dir") and not values.get("ros_setup"):
            if not isinstance(values["project_dir"], (str, Path)):
                raise ValueError("project_dir must be a path")
            values["ros_setup"] = Path(values["project_dir"]) / "ros2/install/setup.bash"
    for name in (
        "motion_profile",
        "safety_parameters",
        "navigation_reference",
        "navigation_parameters",
        "lidar_overlay",
    ):
        if values.get(name):
            selected = Path(values[name])
            values[name] = selected if selected.is_absolute() else path.parent.absolute() / selected
    if values.get("kind") == "simulation" and values.get("container") is not None:
        raise ValueError("container deployment is only supported for real profiles")
    # //Compatible: explicit legacy --profile files retain their individual paths.
    profile = VehicleProfile.model_validate(values)
    profile._upgrade = upgrade
    profile._previous_project_dir = previous_project
    return profile
