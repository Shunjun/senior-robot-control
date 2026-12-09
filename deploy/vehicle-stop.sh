#!/bin/bash
set -eu
umask 077
# Versioned native/container entry: the caller owns Docker routing and Python selection.
[[ $# == 2 ]] || { echo "vehicle-stop.sh: expected python control-directory" >&2; exit 2; }
python=$1
control=$2
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec "$python" -B "$script_dir/vehicle-supervise.py" stop --live-dir "$control"
