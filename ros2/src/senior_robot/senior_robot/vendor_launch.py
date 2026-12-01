"""Private installed-driver prefix with the service-owned recovery boundary."""

import logging
import os
import shlex
import sys
from pathlib import Path

from senior_contracts.wire import RecoveryModuleId

from vehicle_core.launch_recovery import run_node

_LOG = logging.getLogger(__name__)


def restart_prefix() -> str:
    return shlex.join([sys.executable, "-m", "senior_robot.vendor_launch", "--"])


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
    basename = Path(command[0]).name
    module: RecoveryModuleId | None = (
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
