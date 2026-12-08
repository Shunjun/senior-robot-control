#!/usr/bin/env bash
# An isolated Linux VM/container only. Does not install packages or change services.
set -eo pipefail
test "$(uname -s)" = Linux
test -n "${ROS_DOMAIN_ID:-}" || { echo 'Set an isolated ROS_DOMAIN_ID first' >&2; exit 2; }
source /opt/ros/humble/setup.bash
lidar_root=$(cd "$(dirname "$0")/../.." && pwd)
validation_root=${N10PLUS_BUILD_ROOT:-/tmp/n10plus-humble-validation}
mkdir -p "$validation_root"
case "${1:-test}" in
  all)
    exec 3>&1
    exec > "$validation_root/final-run.log" 2>&1
    trap 'cat "$validation_root/final-run.log" >&3' EXIT
    date -u
    sha256sum "$lidar_root/lslidar_driver/src/scan_builder.cpp" \
      "$lidar_root/lslidar_driver/test/test_serial_reconnect.py"
    for mode in build ament-test launch verify; do
      bash "$0" "$mode"
    done
    ;;
  preflight)
    python3 -m pytest -c /dev/null -v "$lidar_root/lslidar_driver/test/test_serial_reconnect.py"
    ;;
  build)
    cd "$validation_root"
    colcon --log-base "$validation_root/log" build --base-paths "$lidar_root" \
      --packages-up-to lslidar_driver --build-base "$validation_root/build" \
      --install-base "$validation_root/install" --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
    ;;
  test)
    source "$validation_root/install/local_setup.bash"
    python3 -m pytest -c /dev/null -v "$lidar_root/lslidar_driver/test/test_serial_reconnect.py" \
      --junitxml="$validation_root/pty-results.xml" 2>&1 | tee "$validation_root/pty-run.log"
    ;;
  ament-test)
    source "$validation_root/install/local_setup.bash"
    cd "$validation_root"
    colcon --log-base "$validation_root/log-test" test --base-paths "$lidar_root" \
      --packages-select lslidar_driver --event-handlers console_direct+
    colcon test-result --test-result-base "$validation_root/build" --verbose
    ;;
  launch)
    source "$validation_root/install/local_setup.bash"
    N10PLUS_TEST_LAUNCH=1 python3 -m pytest -c /dev/null -v \
      "$lidar_root/lslidar_driver/test/test_serial_reconnect.py" -k uart_dual_echo \
      --junitxml="$validation_root/launch-results.xml"
    ;;
  verify)
    source "$validation_root/install/local_setup.bash"
    vendor_args=()
    if test -n "${N10PLUS_VENDOR_MSGS:-}"; then
      vendor_args=(--vendor-msgs "$N10PLUS_VENDOR_MSGS")
    fi
    python3 "$lidar_root/lslidar_driver/test/verify_install.py" \
      --install-root "$validation_root/install" "${vendor_args[@]}"
    ;;
  *) echo 'usage: run_humble_validation.sh [preflight|build|test|ament-test|launch|verify|all]' >&2; exit 2 ;;
esac
