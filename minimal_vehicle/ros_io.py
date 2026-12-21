"""ROS 2 LaserScan, Odometry and Twist adapter for independent hardware nodes."""

import asyncio
import math
import os
import re
import time
from collections.abc import Callable, Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol

from minimal_vehicle.drive import (
    COMMAND_TIMEOUT_SECONDS,
    ChassisLink,
    Drive,
    NavigationRun,
    Velocity,
)
from vehicle_core.sensor_policy import default_policy

if TYPE_CHECKING:
    from sensor_msgs.msg import LaserScan

    from minimal_vehicle.startup_ros import StartupObserver
    from minimal_vehicle.telemetry import Telemetry

PUBLISH_INTERVAL_SECONDS = 0.05
CHASSIS_LINK_TOPIC = "/minimal_vehicle/chassis_link"


def parse_chassis_link(data: str) -> ChassisLink | None:
    match = re.fullmatch(r"(c[0-9]+_[0-9]+_[0-9]+) (connected|disconnected)", data)
    if match is None:
        return None
    generation, state = match.groups()
    return ChassisLink(generation, state == "connected")


class ScanMessage(Protocol):
    """Fields needed from sensor_msgs/msg/LaserScan."""

    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: Sequence[float]


class Vector(Protocol):
    """Fields written on a Twist vector."""

    x: float
    z: float


class TwistMessage(Protocol):
    """Fields needed from geometry_msgs/msg/Twist."""

    linear: Vector
    angular: Vector


class TwistPublisher(Protocol):
    """Publisher interface used by the adapter."""

    def publish(self, message: TwistMessage) -> None: ...


def scan_returns(scan: ScanMessage) -> Iterator[tuple[float, float]]:
    """Yield physical returns as angle and distance in the laser frame."""
    if (
        not all(
            math.isfinite(value)
            for value in (
                scan.angle_min,
                scan.angle_increment,
                scan.range_min,
                scan.range_max,
            )
        )
        or not 0 <= scan.range_min <= scan.range_max
    ):
        return
    for index, distance in enumerate(scan.ranges):
        if scan.range_min <= distance <= scan.range_max:
            yield scan.angle_min + index * scan.angle_increment, distance


@dataclass(frozen=True)
class ScanSectors:
    """Scan alignment to the vehicle and forward/rear sector half widths in radians."""

    yaw_offset_rad: float
    front_half_angle_rad: float
    rear_half_angle_rad: float

    def __post_init__(self) -> None:
        if not math.isfinite(self.yaw_offset_rad):
            raise ValueError("scan yaw offset must be finite")
        if (
            not 0 < self.front_half_angle_rad <= math.pi / 2
            or not 0 < self.rear_half_angle_rad <= math.pi / 2
        ):
            raise ValueError("sector half angles must be in (0, pi/2]")

    def distances(self, scan: ScanMessage) -> tuple[float | None, float | None]:
        """Find the nearest physical return in each configured sector."""
        front = math.inf
        rear = math.inf
        for ray_angle, distance in scan_returns(scan):
            angle = abs(math.remainder(ray_angle + self.yaw_offset_rad, math.tau))
            if angle <= self.front_half_angle_rad:
                front = min(front, distance)
            if math.pi - angle <= self.rear_half_angle_rad:
                rear = min(rear, distance)
        return (front if math.isfinite(front) else None, rear if math.isfinite(rear) else None)


def observe_scan(
    drive: Drive, telemetry: "Telemetry", sectors: ScanSectors, scan: "LaserScan"
) -> None:
    """Use the complete scan for driving and retain it for independent display."""
    drive.observe(*sectors.distances(scan))
    telemetry.observe_scan(scan)


def publish_twist(
    publisher: TwistPublisher,
    twist_factory: Callable[[], TwistMessage],
    velocity: Velocity,
) -> None:
    """Publish linear x and angular z using a fresh Twist."""
    twist = twist_factory()
    twist.linear.x = velocity.linear
    twist.angular.z = velocity.turn
    publisher.publish(twist)


class _TerrainOutput:
    """Match a single controller decision to its physical projection and run."""

    def __init__(self, run, clock, sectors):
        self.run = run
        self.clock = clock
        self.sectors = ScanSectors(0, sectors.front_half_angle_rad, sectors.rear_half_angle_rad)
        self.source = ""
        self.retired = set()
        self.generation = self.latest = self.sequence = self.barrier = 0
        self.last_clock = clock.now().nanoseconds

    def now(self):
        now = self.clock.now().nanoseconds
        if now < self.last_clock:
            self.latest = self.barrier = 0
            if self.source:
                self.retired.add(self.source)
            self.source = ""
            self.invalidate()
        self.last_clock = now
        return now

    def invalidate(self):
        self.run.permit_deadline = 0.0
        self.run.receive(0, 0)

    def stop(self):
        self.barrier = self.now()
        self.invalidate()

    def project(self, message):
        scan = message.scan
        stamp = scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec
        age = (self.now() - stamp) / 1e9
        remaining = default_policy().hard_age_s - age
        if (
            not message.source
            or message.source in self.retired
            or stamp <= 0
            or scan.header.stamp.nanosec >= 10**9
            or age < 0
            or remaining <= 0
        ):
            return
        if message.source != self.source:
            if stamp < self.latest:
                return
            if self.source:
                self.retired.add(self.source)
        elif message.generation < self.generation:
            return
        if (message.source, message.generation) != (self.source, self.generation):
            self.source, self.generation = message.source, message.generation
            self.latest = 0
            self.invalidate()
        if message.epoch_only or stamp <= self.latest:
            return
        self.latest = stamp
        if (
            scan.header.frame_id != "base_footprint"
            or not scan.ranges
            or not (
                math.isfinite(scan.angle_min)
                and 0 < scan.angle_increment < math.inf
                and 0 <= scan.range_min < scan.range_max < math.inf
            )
        ):
            self.invalidate()
            self.run.observe_projection(None, None, 0.0)
            return
        self.run.observe_projection(*self.sectors.distances(scan), remaining)

    def checked(self, decision):
        now = self.now()
        if decision.sequence <= self.sequence:
            return
        self.sequence = decision.sequence
        v, w = decision.twist.linear.x, decision.twist.angular.z
        if not v and not w:
            self.stop()
            return
        stamp = min(decision.lidar_stamp, decision.depth_stamp)
        until = min(
            decision.deadline,
            decision.issued + round(COMMAND_TIMEOUT_SECONDS * 1e9),
            stamp + round(default_policy().hard_age_s * 1e9),
        )
        if not (
            decision.source
            and (decision.source, decision.generation) == (self.source, self.generation)
            and self.barrier < decision.issued <= now < until
            and 0 < decision.lidar_stamp == self.latest
            and 0 < decision.depth_stamp <= decision.issued
            and decision.lidar_stamp <= decision.issued
        ):
            self.invalidate()
            return
        self.run.permit_deadline = time.monotonic() + (until - now) / 1e9
        self.run.receive(v, w)


class RosIO:
    """Adapt the configured ROS topics without importing any existing vehicle stack."""

    def __init__(
        self,
        *,
        scan_topic: str,
        twist_topic: str,
        odom_topic: str | None,
        sectors: ScanSectors,
        chassis_required: bool = False,
    ) -> None:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String

        self._rclpy = rclpy
        self._sectors = sectors
        self._scan_topic = scan_topic
        self._scan_type = LaserScan
        self._odom_topic = odom_topic
        self._odom_type = Odometry
        self._scan_qos = qos_profile_sensor_data
        self._twist_type = Twist
        self._telemetry_type = String
        self._chassis_required = chassis_required

        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        try:
            self._node = rclpy.create_node("minimal_vehicle")
            try:
                self._publisher = (
                    None if chassis_required else self._node.create_publisher(Twist, twist_topic, 1)
                )
            except Exception:
                self._node.destroy_node()
                raise
        except Exception:
            rclpy.shutdown()
            raise

    @contextmanager
    def navigation_output(self, drive: Drive, topic: str) -> Iterator[NavigationRun]:
        """Bind one fresh navigation_session topic on the ROS event loop.

        Exit before terminating the session. A resumed goal needs a new topic
        because Twist carries no goal identity.
        """
        if not re.fullmatch(r"/minimal_vehicle/nav2/run_[0-9a-f]{32}/cmd_vel", topic):
            raise ValueError("expected a private Nav2 run topic")
        run = drive.start_navigation()

        run.projected = bool(os.environ.get("SENIOR_TERRAIN_SWEEP"))
        subscriptions = []

        def receive(message: TwistMessage) -> None:
            if not run.projected:
                run.receive(message.linear.x, message.angular.z)
            elif not message.linear.x and not message.angular.z:
                # ControllerServer also publishes zero on cancellation and
                # completion. Its unnumbered nonzero messages grant nothing.
                output.stop()

        try:
            if run.projected:
                from lslidar_msgs.msg import TerrainCommand, TerrainRisk

                output = _TerrainOutput(run, self._node.get_clock(), self._sectors)

                subscriptions.append(
                    self._node.create_subscription(
                        TerrainRisk, "/terrain/risk", output.project, self._scan_qos
                    )
                )
                subscriptions.append(
                    self._node.create_subscription(
                        TerrainCommand, topic + "/checked", output.checked, 1
                    )
                )
            subscriptions.append(
                self._node.create_subscription(self._twist_type, topic, receive, 1)
            )
            yield run
        finally:
            run.revoke()
            for subscription in subscriptions:
                self._node.destroy_subscription(subscription)

    def publish(self, velocity: Velocity) -> None:
        """Send a command to the configured Twist topic."""
        if self._publisher is not None:
            publish_twist(self._publisher, self._twist_type, velocity)

    def _receive_chassis_link(
        self,
        message: str,
        drive: Drive,
        interrupted: Callable[[], None] | None,
    ) -> None:
        link = parse_chassis_link(message)
        if link is not None:
            self._apply_chassis_link(link, drive, interrupted)

    def _apply_chassis_link(
        self,
        link: ChassisLink,
        drive: Drive,
        interrupted: Callable[[], None] | None,
    ) -> None:
        if link == drive.chassis_link:
            return
        if self._publisher is not None:
            self._node.destroy_publisher(self._publisher)
            self._publisher = None
        drive.update_chassis_link(link)
        if interrupted is not None:
            interrupted()
        if link.connected:
            # DDS cannot deliver a queued Twist from another connection to this reader.
            self._publisher = self._node.create_publisher(
                self._twist_type,
                f"/cmd_vel/{link.generation}",
                1,
            )

    def observe_startup(self, config):
        """Attach startup subscriptions to this context and existing spin loop."""
        from minimal_vehicle.startup_ros import StartupObserver

        return StartupObserver(self._node, config)

    async def run(
        self,
        drive: Drive,
        telemetry: "Telemetry",
        *,
        raw_witness: Callable[["LaserScan"], None] | None = None,
        chassis_interrupted: Callable[[], None] | None = None,
        startup: "StartupObserver | None" = None,
    ) -> None:
        """Process sensor messages and periodically republish the drive output."""

        def receive_scan(scan: "LaserScan") -> None:
            observe_scan(drive, telemetry, self._sectors, scan)
            if raw_witness is not None:
                raw_witness(scan)

        subscription = self._node.create_subscription(
            self._scan_type,
            self._scan_topic,
            receive_scan,
            self._scan_qos,
        )
        odometry = None
        vehicle_telemetry = None
        chassis_subscription = None
        fenced = startup is not None and startup.state_path is not None
        chassis_owner = None
        reader_epoch = None

        def subscribe_chassis(topic: str):
            from rclpy.qos import DurabilityPolicy, QoSProfile

            nonlocal reader_epoch
            epoch = reader_epoch = object()

            def receive(message):
                if reader_epoch is epoch:
                    self._receive_chassis_link(message.data, drive, chassis_interrupted)

            return self._node.create_subscription(
                self._telemetry_type,
                topic,
                receive,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )

        try:
            if self._chassis_required and not fenced:
                # //Compatible: independent and one-shot startup use the original topic.
                chassis_subscription = subscribe_chassis(CHASSIS_LINK_TOPIC)
            vehicle_telemetry = self._node.create_subscription(
                self._telemetry_type,
                "/senior/vehicle_telemetry",
                telemetry.observe_vehicle_telemetry,
                1,
            )
            if self._odom_topic is not None:
                odometry = self._node.create_subscription(
                    self._odom_type,
                    self._odom_topic,
                    telemetry.observe_odometry,
                    self._scan_qos,
                )
            loop = asyncio.get_running_loop()
            next_publish = loop.time()
            while self._rclpy.ok():
                self._rclpy.spin_once(self._node, timeout_sec=0)
                now = loop.time()
                if now >= next_publish:
                    if startup is not None:
                        current_owner = startup.refresh()
                        if fenced and current_owner != chassis_owner:
                            chassis_owner = current_owner
                            reader_epoch = None
                            if chassis_subscription is not None:
                                self._node.destroy_subscription(chassis_subscription)
                                chassis_subscription = None
                            link = drive.chassis_link
                            if link is not None:
                                self._apply_chassis_link(
                                    ChassisLink(link.generation, False), drive, chassis_interrupted
                                )
                            if self._chassis_required and chassis_owner is not None:
                                chassis_subscription = subscribe_chassis(
                                    f"{CHASSIS_LINK_TOPIC}/g{chassis_owner}"
                                )
                    drive.refresh()
                    next_publish += PUBLISH_INTERVAL_SECONDS
                    if next_publish <= now:
                        next_publish = now + PUBLISH_INTERVAL_SECONDS
                elif drive.velocity != Velocity() and drive.command_expired:
                    drive.refresh()
                # spin_once dispatches only one callback across all subscriptions.
                await asyncio.sleep(0.005)
        finally:
            reader_epoch = None
            drive.revoke_navigation()
            self._node.destroy_subscription(subscription)
            if odometry is not None:
                self._node.destroy_subscription(odometry)
            if vehicle_telemetry is not None:
                self._node.destroy_subscription(vehicle_telemetry)
            if chassis_subscription is not None:
                self._node.destroy_subscription(chassis_subscription)

    def close(self) -> None:
        """Destroy ROS entities and shut down the context."""
        self._node.destroy_node()
        self._rclpy.try_shutdown()
