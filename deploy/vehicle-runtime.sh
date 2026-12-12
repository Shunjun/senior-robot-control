#!/bin/bash
set -eo pipefail
umask 077
unset SENIOR_VEHICLE_TOKEN
# //Compatible: discard a retired caller secret before loading any hardware environment.
unset MINIMAL_VEHICLE_TOKEN
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
[[ ${1:-} == run || ${1:-} == check ]] || { echo "vehicle-runtime.sh: expected run/check" >&2; exit 2; }
action=$1; shift
while [[ $# -gt 0 ]]; do
  [[ $# -ge 2 ]] || exit 2
  case "$1" in
    --config) config=$2 ;;
    --credentials) credential=$2 ;;
    --ros-domain) domain=$2 ;;
    --lidar-overlay) overlay=$2 ;;
    --python) python=$2 ;;
    --project-dir) project=$2 ;;
    --ros-setup) ros_setup=$2 ;;
    --vendor-setup) vendor_setup=$2 ;;
    *) echo "vehicle-runtime.sh: invalid option" >&2; exit 2 ;;
  esac
  shift 2
done
for required in config credential domain overlay python project ros_setup vendor_setup; do
  [[ -n ${!required:-} ]] || { echo "vehicle-runtime.sh: missing $required" >&2; exit 2; }
done
live=$(dirname -- "$config")
control=$(dirname -- "$credential")
[[ "$config" == "$control/config.json" && "$credential" == "$control/device.json" ]] || {
  echo "vehicle-runtime.sh: config and credentials must use the same control directory" >&2; exit 2;
}
arguments=(--live-dir "$live" --control-dir "$control" --lidar-overlay "$overlay"
           --config "$config" --credentials "$credential" --ros-domain "$domain"
           --project-dir "$project")
# ROS setup scripts are not guaranteed to support nounset.
# Rebuild SDK paths without inheriting caller project/source directories.
export PYTHONPATH=
source "$ros_setup"
source "$vendor_setup"
export PYTHONDONTWRITEBYTECODE=1
export TMPDIR="$control/.tmp"
if [[ ${action:-run} == run ]]; then mkdir -p -- "$TMPDIR"; fi
export ROS_HOME="$live/ros-home" ROS_LOG_DIR="$live/ros-log"
source "$overlay/local_setup.bash"
export PYTHONPATH="$project:$project/contracts/src:$project/senior_control/src${PYTHONPATH:+:$PYTHONPATH}"
# Python 3.10 puts cwd before PYTHONPATH for -m/-c; it must be the versioned code root.
cd -- "$project"
if [[ ${action:-run} == check ]]; then
  exec "$python" -B -c '
import json, os, sys
from pathlib import Path
import rclpy, sensor_msgs.msg, nav_msgs.msg, geometry_msgs.msg, std_msgs.msg, minimal_vehicle.agent
from ament_index_python.packages import get_package_prefix
overlay = Path(sys.argv[2]).resolve()
for package in ("lslidar_driver", "lslidar_msgs", "turn_on_wheeltec_robot"):
    if not Path(get_package_prefix(package)).resolve().is_relative_to(overlay):
        raise ValueError("driver package is not from the selected overlay")
from turn_on_wheeltec_robot.msg import ImuCalibration
import turn_on_wheeltec_robot.msg
if not Path(turn_on_wheeltec_robot.msg.__file__).resolve().is_relative_to(overlay):
    raise ValueError("chassis message is not from selected overlay")
if not (Path(get_package_prefix("turn_on_wheeltec_robot")) / "lib/turn_on_wheeltec_robot/wheeltec_robot_node").is_file():
    raise ValueError("chassis executable missing")
native = Path(sys.argv[3]) / "native-install/libexec/minimal_vehicle/vehicle_telemetry_node"
# //Compatible: old program installations do not contain the display telemetry asset.
if native.exists():
    import subprocess
    get_package_prefix("slam_toolbox")
    if not os.access(native, os.X_OK):
        raise ValueError("telemetry program is not executable")
    linked = subprocess.run(["ldd", str(native)], capture_output=True, text=True, check=True)
    if "not found" in linked.stdout:
        raise ValueError("telemetry program dependencies are unavailable")
if os.environ.get("SENIOR_VEHICLE_MAPPING") == "1" or "mapping" in json.loads(Path(sys.argv[1]).read_bytes()):
    import tf2_ros
    get_package_prefix("slam_toolbox")
    from types import SimpleNamespace
    from senior_contracts.snapshot import VehicleDimensions
    from minimal_vehicle.nav2 import navigation_preflight
    value = json.loads(Path(sys.argv[1]).read_bytes())
    dimensions = value.get("vehicle_dimensions")
    reason = navigation_preflight(SimpleNamespace(
        odom_frame=value.get("mapping", {}).get("odom_frame"),
        tf_topic=value.get("mapping", {}).get("tf_topic", "/tf"),
        tf_static_topic=value.get("mapping", {}).get("tf_static_topic", "/tf_static")),
        VehicleDimensions.model_validate(dimensions) if dimensions else None, overlay)
    if reason:
        print("navigation unavailable: " + reason, file=sys.stderr)
' "$config" "$overlay" "$project"
fi
exec "$python" -Bu "$script_dir/vehicle-supervise.py" run "${arguments[@]}"
