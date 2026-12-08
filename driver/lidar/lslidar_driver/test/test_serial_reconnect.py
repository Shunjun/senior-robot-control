"""Three approved end-to-end scenarios: real UART bytes -> Humble /scan.

Run after sourcing the built overlay and explicitly setting an isolated
ROS_DOMAIN_ID (for example 186) and ROS_LOCALHOST_ONLY=1.
Removing second-echo projection, connection reset, or interruptible reading must
break the corresponding observable scan/exit assertion below.
"""

import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
from n10plus_fixture import packet, replace_alias, write_all

pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="requires Linux poll/termios/PTYS")


@pytest.fixture
def uart(tmp_path):
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if not domain.isdecimal() or not 0 <= int(domain) <= 232:
        pytest.skip("set an explicit isolated ROS_DOMAIN_ID before running N10Plus PTY tests")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        pytest.skip("N10Plus PTY tests require ROS_LOCALHOST_ONLY=1")
    rclpy = pytest.importorskip("rclpy", reason="ROS 2 is unavailable on this host")
    packages = pytest.importorskip(
        "ament_index_python.packages", reason="ROS package index unavailable"
    )
    pytest.importorskip("sensor_msgs.msg", reason="ROS sensor_msgs unavailable")
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    try:
        prefix = packages.get_package_prefix("lslidar_driver")
    except packages.PackageNotFoundError:
        pytest.skip("build and source the isolated N10Plus driver overlay first")
    binary = Path(prefix) / "lib/lslidar_driver/lslidar_driver_node"
    if not binary.is_file():
        pytest.skip("the isolated N10Plus driver executable is unavailable")
    rclpy.init()
    node = rclpy.create_node("n10plus_pty_observer")
    scans = []
    subscription = node.create_subscription(
        LaserScan, "/scan", scans.append, qos_profile_sensor_data
    )
    alias = tmp_path / "wheeltec_lidar"
    master, slave = os.openpty()
    replace_alias(alias, os.ttyname(slave))
    os.close(slave)
    log = (tmp_path / "driver.log").open("w+")
    use_launch = os.environ.get("N10PLUS_TEST_LAUNCH") == "1"
    command = (
        ["ros2", "launch", "lslidar_driver", "n10plus.launch.py", f"serial_port:={alias}"]
        if use_launch
        else [str(binary), "--ros-args", "-r", "__ns:=/x10", "-p", f"serial_port:={alias}"]
    )
    child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    class UART:
        def __init__(self):
            self.master = master
            self.child = child
            self.scans = scans
            self.alias = alias

        def spin(self, duration):
            end = time.monotonic() + duration
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=max(0, min(0.02, end - time.monotonic())))
                assert child.poll() is None, self.logs()

        def logs(self):
            log.flush()
            return (tmp_path / "driver.log").read_text()

        def wait_open(self, target, timeout=4):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                self.spin(0.02)
                candidates = [str(child.pid)]
                if use_launch:
                    children = Path(f"/proc/{child.pid}/task/{child.pid}/children")
                    if children.exists():
                        candidates.extend(children.read_text().split())
                opened = []
                for pid in candidates:
                    try:
                        opened.extend(os.readlink(fd) for fd in Path(f"/proc/{pid}/fd").iterdir())
                    except FileNotFoundError:
                        continue
                if target in opened:
                    # Allow tcsetattr/flush to finish before feeding bytes.
                    self.spin(0.1)
                    return
            pytest.fail(f"driver did not open {target}: {self.logs()}")

        def feed(self, start=0, end=36000, distance_mm=4000, echo_mm=2000, landmark=False):
            for angle in range(start, end, 500):
                if landmark and angle == 9000:
                    corrupt = bytearray(packet(9000, 9499, 500, 500))
                    corrupt[-1] ^= 1
                    write_all(self.master, corrupt)
                write_all(
                    self.master,
                    packet(angle, (angle + 499) % 36000, distance_mm, echo_mm, landmark),
                )
                self.spin(0.002)

        def await_scan(self, previous=0):
            end = time.monotonic() + 3
            while len(scans) <= previous and time.monotonic() < end:
                self.spin(0.02)
            assert len(scans) > previous, self.logs()
            return scans[-1]

    uart = UART()
    try:
        uart.wait_open(os.readlink(alias))
        # DDS discovery completes before any non-transient sensor publication.
        end = time.monotonic() + 4
        while node.count_publishers("/scan") == 0 and time.monotonic() < end:
            uart.spin(0.05)
        assert node.count_publishers("/scan") == 1, uart.logs()
        uart.spin(0.3)
        (endpoint,) = node.get_publishers_info_by_topic("/scan")
        assert (endpoint.node_name, endpoint.node_namespace) == ("lslidar_driver_node", "/x10")
        yield uart
    finally:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT if use_launch else signal.SIGTERM)
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
        if uart.master is not None:
            os.close(uart.master)
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
        log.close()


def test_uart_dual_echo_reaches_scan(uart):
    # Start near the seam: an uninitialized previous angle must not fake a wrap.
    uart.feed(start=35100)
    uart.spin(0.1)
    assert not uart.scans, "startup half sweep must be discarded"
    uart.feed(landmark=True)
    uart.feed(end=500)
    scan = uart.await_scan()
    assert scan.header.frame_id == "laser"
    assert scan.angle_min == pytest.approx(-math.pi)
    assert scan.angle_max == pytest.approx(math.pi)
    assert scan.angle_increment == pytest.approx(2 * math.pi / 540)
    assert len(scan.ranges) == len(scan.intensities) == 540
    assert (scan.range_min, scan.range_max) == pytest.approx((0.15, 50.0))
    assert scan.time_increment == scan.scan_time == 0
    assert scan.header.stamp.sec > 0
    returns = [
        (distance, intensity)
        for distance, intensity in zip(scan.ranges, scan.intensities, strict=True)
        if math.isfinite(distance)
    ]
    assert len(returns) > 400
    assert all(
        (distance == pytest.approx(2.0) and intensity == 42)
        or (distance == pytest.approx(1.0) and intensity == 99)
        for distance, intensity in returns
    )
    landmark_angles = [
        scan.angle_min + index * scan.angle_increment
        for index, intensity in enumerate(scan.intensities)
        if intensity == 99
    ]
    assert len(landmark_angles) >= 5
    assert all(-1.68 < angle < -1.55 for angle in landmark_angles), "scan direction changed"
    assert all(
        math.isnan(intensity)
        for distance, intensity in zip(scan.ranges, scan.intensities, strict=True)
        if math.isinf(distance)
    )


def test_reenumeration_discards_partial_packet_and_sweep(uart):
    uart.feed(start=18000, distance_mm=3000, echo_mm=1000)
    uart.feed(end=18000, distance_mm=3000, echo_mm=1000)
    write_all(uart.master, packet(18000, 18499, 3000, 1000)[:37])
    uart.spin(0.05)
    assert not uart.scans
    original_pid = uart.child.pid
    old_target = os.readlink(uart.alias)
    # Allocate B while A still exists so this actually changes the alias target.
    master, slave = os.openpty()
    new_target = os.ttyname(slave)
    os.close(uart.master)
    uart.master = None
    uart.alias.unlink()
    try:
        uart.spin(1.2)
        replace_alias(uart.alias, new_target)
    finally:
        uart.master = master
        os.close(slave)
    uart.wait_open(new_target)
    assert uart.child.pid == original_pid
    if old_target != new_target:
        opened = [
            os.readlink(fd).removesuffix(" (deleted)")
            for fd in Path(f"/proc/{original_pid}/fd").iterdir()
        ]
        assert old_target not in opened, "old disconnected fd is still owned"
    reconnect_ns = time.time_ns()
    uart.feed(start=18000, distance_mm=9000, echo_mm=7000)
    uart.spin(0.1)
    assert not uart.scans, "old half sweep must not survive the new connection"
    uart.feed(distance_mm=9000, echo_mm=7000)
    uart.feed(end=500, distance_mm=9000, echo_mm=7000)
    scan = uart.await_scan()
    assert scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec >= reconnect_ns
    finite = [distance for distance in scan.ranges if math.isfinite(distance)]
    assert len(finite) > 400
    assert all(distance == pytest.approx(7.0) for distance in finite)


def test_partial_packet_stop_is_bounded(uart):
    write_all(uart.master, packet(1000, 1499)[:13])
    uart.spin(0.1)
    started = time.monotonic()
    uart.child.send_signal(signal.SIGTERM)
    try:
        result = uart.child.wait(timeout=1)
    except subprocess.TimeoutExpired:
        pytest.fail("partial-packet read prevented shutdown within one second")
    assert result == 0, uart.logs()
    assert time.monotonic() - started < 1
