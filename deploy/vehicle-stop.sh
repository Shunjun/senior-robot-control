#!/bin/bash
set -eu
umask 077
# Versioned native/container entry: the caller owns Docker routing and Python selection.
if [[ $# == 2 ]]; then
  python=$1
  live=$2
  script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
  exec "$python" -B "$script_dir/vehicle-supervise.py" stop --live-dir "$live"
fi
# //Compatible: already installed static unit; retire it before CLI takeover.
live=${1:-/home/wheeltec/ros2_shared_dir/senior-minimal-vehicle}
exec /usr/bin/docker exec ros2 \
  /home/wheeltec/ros2_shared_dir/senior-robot-control/.venv/bin/python -B \
  "$live/deploy/vehicle-supervise.py" stop --live-dir "$live"
