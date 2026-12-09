#!/bin/bash
set -eo pipefail
umask 077
unset MINIMAL_VEHICLE_TOKEN
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ $# == 3 && $1 == run && $2 != --* ]]; then
  # //Compatible: already installed static units retain their original invocation.
  live=$2; overlay=$3
  control=${MINIMAL_VEHICLE_CONTROL_DIR:-/home/wheeltec/ros2_shared_dir/senior-control}
  python=${MINIMAL_VEHICLE_PYTHON:-/home/wheeltec/ros2_shared_dir/senior-robot-control/.venv/bin/python}
  ros_setup=${MINIMAL_VEHICLE_ROS_SETUP:-/opt/ros/humble/setup.bash}
  vendor_setup=${MINIMAL_VEHICLE_VENDOR_SETUP:-/home/wheeltec/wheeltec_ros2/install/setup.bash}
  project=$live
  arguments=(--live-dir "$live" --control-dir "$control" --lidar-overlay "$overlay")
else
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
  arguments=(--live-dir "$live" --control-dir "$control" --lidar-overlay "$overlay"
             --config "$config" --credentials "$credential" --ros-domain "$domain"
             --project-dir "$project")
fi
# ROS setup scripts are not guaranteed to support nounset.
# Rebuild SDK paths without inheriting caller project/source directories.
export PYTHONPATH=
source "$ros_setup"
source "$vendor_setup"
export PYTHONDONTWRITEBYTECODE=1
export ROS_HOME="$live/ros-home" ROS_LOG_DIR="$live/ros-log"
if [[ ${action:-run} == check ]]; then
  source "$overlay/local_setup.bash"
fi
export PYTHONPATH="$project:$project/contracts/src:$project/senior_control/src${PYTHONPATH:+:$PYTHONPATH}"
# Python 3.10 puts cwd before PYTHONPATH for -m/-c; it must be the versioned code root.
cd -- "$project"
if [[ ${action:-run} == check ]]; then
  exec "$python" -B -c '
import json, sys
from pathlib import Path
import rclpy, sensor_msgs.msg, nav_msgs.msg, geometry_msgs.msg, minimal_vehicle.agent
from ament_index_python.packages import get_package_prefix
overlay = Path(sys.argv[2]).resolve()
for package in ("lslidar_driver", "lslidar_msgs"):
    if not Path(get_package_prefix(package)).resolve().is_relative_to(overlay):
        raise ValueError("lidar package is not from the selected overlay")
get_package_prefix("turn_on_wheeltec_robot")
if "mapping" in json.loads(Path(sys.argv[1]).read_bytes()):
    import tf2_ros
    get_package_prefix("slam_toolbox")
' "$config" "$overlay"
fi
exec "$python" -Bu "$script_dir/vehicle-supervise.py" run "${arguments[@]}"
