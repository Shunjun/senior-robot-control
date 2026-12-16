"""Exercise the installed chassis driver against Linux PTYs, with isolated ROS 2."""

import os
import select
import signal
import subprocess
import sys
import termios
import time
from functools import reduce
from operator import xor
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="requires Linux PTY behavior")

ZERO_COMMAND = bytes([0x7B, *([0] * 8), 0x7B, 0x7D])


def feedback(linear_mm_s=500):
    body = bytes([0x7B, 0]) + linear_mm_s.to_bytes(2, "big") + bytes(18)
    return body + bytes([reduce(xor, body), 0x7D])


@pytest.fixture
def chassis(tmp_path):
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if not domain.isdecimal() or not 0 <= int(domain) <= 232:
        pytest.skip("set a dedicated ROS_DOMAIN_ID for the PTY test")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        pytest.skip("set ROS_LOCALHOST_ONLY=1 for the PTY test")
    rclpy = pytest.importorskip("rclpy")
    packages = pytest.importorskip("ament_index_python.packages")
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    try:
        prefix = packages.get_package_prefix("turn_on_wheeltec_robot")
    except packages.PackageNotFoundError:
        pytest.skip("source the built chassis overlay")
    binary = Path(prefix) / "lib/turn_on_wheeltec_robot/wheeltec_robot_node"
    rclpy.init()
    node = rclpy.create_node("chassis_pty_observer")
    states, odometry, descriptors = [], [], set()
    node.create_subscription(
        String,
        "/minimal_vehicle/chassis_link",
        lambda msg: states.append(msg.data.split()),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(Odometry, "/odom", odometry.append, 10)
    alias = tmp_path / "wheeltec_controller"

    with (tmp_path / "chassis.log").open("w+") as log:
        child = subprocess.Popen(
            [str(binary), "--ros-args", "-p", f"usart_port_name:={alias}"],
            env={**os.environ, "SENIOR_STARTUP_RUN": "pty_test"},
            stdout=log,
            stderr=subprocess.STDOUT,
        )

        class Chassis:
            def logs(self):
                return Path(log.name).read_text()

            def spin(self, until=lambda: False, timeout=4):
                deadline = time.monotonic() + timeout
                while not until() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.02)
                    assert child.poll() is None, self.logs()
                return until()

            def attach(self):
                master, slave = os.openpty()
                descriptors.update((master, slave))
                new_link = alias.with_suffix(".new")
                new_link.symlink_to(os.ttyname(slave))
                new_link.replace(alias)
                return master, slave

            def close_fd(self, descriptor):
                os.close(descriptor)
                descriptors.remove(descriptor)

            def wait_connected(self, previous=None):
                assert self.spin(
                    lambda: states and states[-1][1] == "connected" and states[-1][0] != previous
                ), Path(log.name).read_text()
                return states[-1][0]

            def wait_disconnected(self):
                assert self.spin(lambda: states and states[-1][1] == "disconnected")

            def command_publisher(self, generation):
                publisher = node.create_publisher(Twist, f"/cmd_vel/{generation}", 1)
                assert self.spin(lambda: publisher.get_subscription_count() == 1)
                return publisher

            def move(self, publisher):
                command = Twist()
                command.linear.x = 0.5
                publisher.publish(command)

        try:
            rig = Chassis()
            rig.states = states
            rig.odometry = odometry
            yield rig
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
                    pytest.fail("chassis did not exit on SIGINT")
            for descriptor in descriptors:
                os.close(descriptor)
            node.destroy_node()
            rclpy.shutdown()


def read_command(master):
    data = b""
    deadline = time.monotonic() + 2
    while len(data) < len(ZERO_COMMAND):
        ready, _, _ = select.select([master], [], [], max(0, deadline - time.monotonic()))
        assert ready, "expected a complete serial command"
        data += os.read(master, len(ZERO_COMMAND) - len(data))
    return data


def test_missing_device_idle_and_partial_frame_reconnect(chassis):
    chassis.wait_disconnected()
    assert chassis.spin(lambda: "retry in 1s" in chassis.logs())
    attached_at = time.monotonic()
    first, _ = chassis.attach()
    first_generation = chassis.wait_connected()
    assert time.monotonic() - attached_at >= 0.8
    assert read_command(first) == ZERO_COMMAND

    os.write(first, feedback()[:12])
    chassis.spin(timeout=0.15)
    assert chassis.states[-1] == [first_generation, "connected"]
    assert not chassis.odometry
    os.write(first, feedback()[12:])
    assert chassis.spin(lambda: len(chassis.odometry) == 1)
    first_x = chassis.odometry[-1].pose.pose.position.x
    old_command = chassis.command_publisher(first_generation)
    os.write(first, feedback()[:12])
    chassis.spin(timeout=0.15)
    chassis.close_fd(first)
    chassis.wait_disconnected()

    second, _ = chassis.attach()
    generation = chassis.wait_connected(first_generation)
    assert read_command(second) == ZERO_COMMAND
    chassis.move(old_command)
    os.write(second, feedback()[12:])
    chassis.spin(timeout=0.15)
    assert len(chassis.odometry) == 1
    assert not select.select([second], [], [], 0)[0]
    os.write(second, feedback())
    assert chassis.spin(lambda: len(chassis.odometry) == 2)
    assert chassis.odometry[-1].pose.pose.position.x == pytest.approx(first_x)
    assert chassis.odometry[-1].twist.twist.linear.x == pytest.approx(0.5)
    os.write(second, feedback())
    assert chassis.spin(lambda: len(chassis.odometry) == 3)
    assert chassis.odometry[-1].pose.pose.position.x > first_x
    chassis.move(chassis.command_publisher(generation))
    assert read_command(second)[3:5] == b"\x01\xf4"


def test_stalled_write_recovers_without_replaying_the_command(chassis):
    master, slave = chassis.attach()
    old = chassis.wait_connected()
    assert read_command(master) == ZERO_COMMAND
    publisher = chassis.command_publisher(old)
    # Leave the read side intact and make the tty unable to transmit.
    termios.tcflow(slave, termios.TCOOFF)
    replacement, _ = chassis.attach()
    chassis.move(publisher)
    chassis.wait_disconnected()
    new = chassis.wait_connected(old)
    assert read_command(replacement) == ZERO_COMMAND
    chassis.move(chassis.command_publisher(new))
    assert read_command(replacement)[3:5] == b"\x01\xf4"
