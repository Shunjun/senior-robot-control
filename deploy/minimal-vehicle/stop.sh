#!/bin/bash
set -eu
umask 077
live=${1:-/home/wheeltec/ros2_shared_dir/senior-minimal-vehicle}
# Host entry: request and confirm shutdown inside the existing shared container.
exec /usr/bin/docker exec ros2 \
  /home/wheeltec/ros2_shared_dir/senior-robot-control/.venv/bin/python -B \
  "$live/deploy/supervise.py" stop --live-dir "$live"
