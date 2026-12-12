"""ROS 2 LaserScan, Odometry and Twist adapter for independent hardware nodes."""

import asyncio
import math
from collections.abc import Callable, Iterator, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Protocol

from minimal_vehicle.drive import Drive, Velocity

if TYPE_CHECKING:
    from sensor_msgs.msg import LaserScan

    from minimal_vehicle.imu_runtime import CalibrationApplication, CalibrationRequest
    from minimal_vehicle.telemetry import Telemetry

PUBLISH_INTERVAL_SECONDS = 0.05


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

    # 约定速度发布器接收一条 Twist 消息。
    def publish(self, message: TwistMessage) -> None: ...


# 检查扫描参数，逐束返回量程内的角度与距离。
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

    # 校验安装偏角和前后扇区半角的有效范围。
    def __post_init__(self) -> None:
        if not math.isfinite(self.yaw_offset_rad):
            raise ValueError("scan yaw offset must be finite")
        if (
            not 0 < self.front_half_angle_rad <= math.pi / 2
            or not 0 < self.rear_half_angle_rad <= math.pi / 2
        ):
            raise ValueError("sector half angles must be in (0, pi/2]")

    # 应用安装偏角后分别求前后扇区最近回波，无回波时返回空值。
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


# 用完整扫描更新驾驶限速，同时保留原始帧供遥测显示。
def observe_scan(
    drive: Drive, telemetry: "Telemetry", sectors: ScanSectors, scan: "LaserScan"
) -> None:
    """Use the complete scan for driving and retain it for independent display."""
    drive.observe(*sectors.distances(scan))
    telemetry.observe_scan(scan)


# 新建 Twist 并填入前向线速度和绕 Z 轴角速度后发布。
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


class RosIO:
    """Adapt the configured ROS topics without importing any existing vehicle stack."""

    # 初始化 ROS 上下文、节点和速度发布器，构造失败时释放已创建资源。
    def __init__(
        self,
        *,
        scan_topic: str,
        twist_topic: str,
        odom_topic: str | None,
        sectors: ScanSectors,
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

        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        try:
            self._node = rclpy.create_node("minimal_vehicle")
            try:
                self._publisher = self._node.create_publisher(Twist, twist_topic, 1)
            except Exception:
                self._node.destroy_node()
                raise
        except Exception:
            rclpy.shutdown()
            raise

    # 复用现有节点发布保留的标定请求并订阅应用回执，启动时选择匹配记录。
    def configure_imu(self, config_path: Path) -> "CalibrationApplication":
        """Reuse this node and context for retained calibration and one matching ack."""
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from turn_on_wheeltec_robot.msg import ImuCalibration

        from minimal_vehicle.imu_calibrate import CaptureConfig
        from minimal_vehicle.imu_runtime import (
            APPLIED_TOPIC,
            REQUEST_TOPIC,
            CalibrationApplication,
        )

        config = CaptureConfig.read(config_path)
        config.prepare_database()
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._imu_publisher = self._node.create_publisher(ImuCalibration, REQUEST_TOPIC, qos)

        # 将请求字段转换为 ROS 标定消息并发布。
        def send(fields: "CalibrationRequest") -> None:
            self._imu_publisher.publish(ImuCalibration(**fields))

        application = CalibrationApplication(config, send)
        self._imu_subscription = self._node.create_subscription(
            ImuCalibration,
            APPLIED_TOPIC,
            application.receive,
            qos,
        )
        application.select()
        return application

    # 将驾驶输出转交当前节点的速度话题。
    def publish(self, velocity: Velocity) -> None:
        """Send a command to the configured Twist topic."""
        publish_twist(self._publisher, self._twist_type, velocity)

    # 按配置订阅传感器并轮询回调，周期性刷新驾驶输出，结束时撤销订阅。
    async def run(
        self,
        drive: Drive,
        telemetry: "Telemetry",
        *,
        forward_scan: Callable[["LaserScan"], None] | None = None,
    ) -> None:
        """Process sensor messages and periodically republish the drive output."""

        # 先更新限速和遥测，再按需把同一帧转发给建图模块。
        def receive_scan(scan: "LaserScan") -> None:
            observe_scan(drive, telemetry, self._sectors, scan)
            if forward_scan is not None:
                forward_scan(scan)

        subscription = self._node.create_subscription(
            self._scan_type,
            self._scan_topic,
            receive_scan,
            self._scan_qos,
        )
        odometry = None
        vehicle_telemetry = None
        try:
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
            while self._rclpy.ok():
                self._rclpy.spin_once(self._node, timeout_sec=0)
                self.publish(drive.velocity)
                await asyncio.sleep(PUBLISH_INTERVAL_SECONDS)
        finally:
            self._node.destroy_subscription(subscription)
            if odometry is not None:
                self._node.destroy_subscription(odometry)
            if vehicle_telemetry is not None:
                self._node.destroy_subscription(vehicle_telemetry)

    # 销毁节点并尝试关闭 ROS 上下文。
    def close(self) -> None:
        """Destroy ROS entities and shut down the context."""
        self._node.destroy_node()
        self._rclpy.try_shutdown()
