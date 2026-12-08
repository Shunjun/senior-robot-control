#!/bin/bash
set -eo pipefail
umask 077

if [[ $# != 3 || $1 != run ]]; then
  echo "Usage: runtime.sh run LIVE_DIR LIDAR_OVERLAY" >&2
  exit 2
fi
live=$2
overlay=$3
control=${MINIMAL_VEHICLE_CONTROL_DIR:-/home/wheeltec/ros2_shared_dir/senior-control}
python=${MINIMAL_VEHICLE_PYTHON:-/home/wheeltec/ros2_shared_dir/senior-robot-control/.venv/bin/python}
ros_setup=${MINIMAL_VEHICLE_ROS_SETUP:-/opt/ros/humble/setup.bash}
vendor_setup=${MINIMAL_VEHICLE_VENDOR_SETUP:-/home/wheeltec/wheeltec_ros2/install/setup.bash}
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)

# //Compatible: retain the installed live Python sources and existing ROS underlay.
# ROS setup scripts are not guaranteed to support nounset.
unset MINIMAL_VEHICLE_TOKEN
source "$ros_setup"
source "$vendor_setup"
export PYTHONDONTWRITEBYTECODE=1
export ROS_HOME="$live/ros-home" ROS_LOG_DIR="$live/ros-log"
export PYTHONPATH="$live:$live/contracts/src:${PYTHONPATH:-}"
exec "$python" -Bu "$script_dir/supervise.py" run \
  --live-dir "$live" --control-dir "$control" --lidar-overlay "$overlay"
