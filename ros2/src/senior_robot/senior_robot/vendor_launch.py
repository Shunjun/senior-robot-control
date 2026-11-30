"""Private WHEELTEC node prefix; the URDF owns this vehicle's camera_link TF."""

import logging
import os
import shlex
import sys
from pathlib import Path

from vehicle_core.launch_recovery import run_node

_LOG = logging.getLogger(__name__)


def restart_prefix() -> str:
    return shlex.join([sys.executable, "-m", "senior_robot.vendor_launch", "--"])


def _duplicate_camera_transform(command: list[str]) -> bool:
    if not command or Path(command[0]).name != "static_transform_publisher":
        return False
    ros_args = False
    names = []
    arguments = iter(command[1:])
    for argument in arguments:
        if argument == "--ros-args":
            ros_args = True
            continue
        if argument == "--":
            ros_args = False
            continue
        if not ros_args:
            continue
        if argument in ("-r", "--remap"):
            remap = next(arguments, "")
        elif argument.startswith("--remap="):
            remap = argument[len("--remap=") :]
        else:
            continue
        key, separator, value = remap.partition(":=")
        if separator and key in ("__node", "__name"):
            names.append(value)
    return bool(names) and all(name == "base_to_camera" for name in names)


def _deleted_serial(pid: int, *, proc_root: Path = Path("/proc")) -> str | None:
    """Observe only the exact owned child; inaccessible/missing proc data is inconclusive."""
    try:
        for descriptor in (proc_root / str(pid) / "fd").iterdir():
            try:
                target = os.readlink(descriptor)
            except OSError:
                continue
            device = target.removesuffix(" (deleted)")
            if (
                device != target
                and Path(device).parent == Path("/dev")
                and Path(device).name.startswith("tty")
            ):
                return f"deleted serial descriptor {descriptor.name}: {target}"
    except OSError:
        pass
    return None


def main() -> int:
    logging.basicConfig(level=logging.INFO, format="[launch_recovery] %(message)s")
    if len(sys.argv) < 3 or sys.argv[1] != "--":
        _LOG.error("expected private vendor prefix followed by -- and original command")
        return 2
    command = sys.argv[2:]
    # //Compatible: older vendor launch files require every original YAML TF key.
    # Skip this one command before spawn; all other nodes retain the sole retry owner.
    if _duplicate_camera_transform(command):
        _LOG.info("skipped vendor base_to_camera: camera_link is owned by the URDF")
        return 0
    basename = Path(command[0]).name
    module = (
        "chassis_driver"
        if basename == "wheeltec_robot_node"
        else "lidar_driver"
        if basename in {"lslidar_driver_node", "ldlidar", "rplidar_node"}
        else None
    )
    try:
        if sys.platform == "linux" and Path(command[0]).name == "lslidar_driver_node":
            return run_node(command, health_check=_deleted_serial, module_id=module)
        return run_node(command, module_id=module)
    except (OSError, ValueError, RuntimeError) as exc:
        _LOG.error("recovery stopped: %s", exc)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
