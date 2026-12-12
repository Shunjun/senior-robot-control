"""Independent, display-only local sensor observations."""

from collections.abc import Callable
from math import atan2, cos, floor, hypot, isfinite, nextafter, sin, tau
from secrets import token_hex
from time import monotonic
from typing import TYPE_CHECKING, TypeVar

from pydantic import ValidationError
from senior_contracts.snapshot import (
    MAX_LIDAR_PREVIEW_POINTS,
    LocalLidar,
    LocalObservations,
    LocalOdometry,
    LocalSensorSample,
    RobotPosePayload,
    ScanPointPayload,
    VehicleTelemetry,
)

from minimal_vehicle.ros_io import scan_returns

if TYPE_CHECKING:
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Header, String

DISPLAY_SECONDS = 2.0
LIDAR_DISPLAY_SECONDS = 0.5
Sample = TypeVar("Sample", bound=LocalSensorSample)


class Telemetry:
    """Retain independent sensor samples and lazily build the latest scan preview."""

    # 绑定扫描投影函数并为遥测来源和缓存初始化状态。
    def __init__(
        self,
        project_scan: Callable[
            [str, list[ScanPointPayload]], tuple[str, list[ScanPointPayload]] | None
        ]
        | None = None,
    ) -> None:
        self._project_scan = project_scan
        self._odom_source = token_hex(32)
        self._lidar_source = token_hex(32)
        self._odometry: LocalOdometry | None = None
        self.wheel_linear_mps: float | None = None
        self._scan: tuple[LocalSensorSample, LaserScan] | None = None
        self._lidar: LocalLidar | None = None
        self.vehicle_telemetry: VehicleTelemetry | None = None

    # 校验原生遥测载荷，保留最近一次通过验证的原始业务数据。
    def observe_vehicle_telemetry(self, message: "String") -> None:
        """Bridge the native payload verbatim; no geometry, timing or sequence policy."""
        try:
            sample = VehicleTelemetry.model_validate_json(message.data)
        except ValidationError:
            return
        self.vehicle_telemetry = sample

    # 从里程计提取实测前向速度与平面位姿，附带来源和时效信息。
    def observe_odometry(self, message: "Odometry") -> None:
        """Capture measured forward speed and pose from the source odometry."""
        linear_x = message.twist.twist.linear.x
        self.wheel_linear_mps = linear_x if isfinite(linear_x) else None
        pose = message.pose.pose
        position = pose.position
        orientation = pose.orientation
        quaternion = (orientation.x, orientation.y, orientation.z, orientation.w)
        norm = hypot(*quaternion)
        if not all(isfinite(value) for value in (position.x, position.y, norm)) or norm == 0:
            return
        if not 0 < len(message.child_frame_id) <= 128:
            return
        x, y, z, w = (value / norm for value in quaternion)
        yaw = atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        sequence = self._odometry.sequence + 1 if self._odometry else 1
        sample = _metadata(message.header, self._odom_source, sequence)
        if sample is not None:
            self._odometry = LocalOdometry(
                **sample.model_dump(),
                child_frame=message.child_frame_id,
                pose=RobotPosePayload(x=position.x, y=position.y, yaw=yaw),
            )

    # 缓存有效扫描并清除上一帧投影，延迟到生成快照时计算。
    def observe_scan(self, message: "LaserScan") -> None:
        """Retain the latest scan without projecting its preview points yet."""
        sequence = self._scan[0].sequence + 1 if self._scan else 1
        sample = _metadata(message.header, self._lidar_source, sequence, LIDAR_DISPLAY_SECONDS)
        if sample is not None:
            self._scan = (sample, message)
            self._lidar = None

    # 按本地单调时钟检查缓存扫描是否仍有效。
    def has_recent_scan(self) -> bool:
        return self._scan is not None and self._scan[0].expires_at > monotonic()

    # 按需投影或复用雷达预览，按原始期限更新各样本剩余时间。
    def snapshot(self) -> LocalObservations | None:
        """Build or reuse the preview, retaining the deadlines of both samples."""
        if self._scan is not None and self._lidar is None:
            sample, message = self._scan
            _, points = scan_preview(message)
            projected = self._project_scan(sample.frame, points) if self._project_scan else None
            frame, points = projected or (sample.frame, points)
            self._lidar = LocalLidar(
                **sample.model_dump(exclude={"frame"}), frame=frame, points=points
            )
        if self._odometry is None and self._lidar is None:
            return None

        now = monotonic()
        return LocalObservations(
            odometry=_with_remaining(self._odometry, now),
            lidar=_with_remaining(self._lidar, now),
        )


# 将回波按两度分箱，每箱选取最接近中心角的点并转为平面坐标。
def scan_preview(message: "LaserScan") -> tuple[int, list[ScanPointPayload]]:
    """Select the return nearest the center of each 2° bin in the laser frame."""
    bin_width = tau / MAX_LIDAR_PREVIEW_POINTS
    bins: dict[int, tuple[float, float, float]] = {}
    count = 0
    for angle, distance in scan_returns(message):
        count += 1
        center = floor(angle / bin_width + 0.5)
        index = center % MAX_LIDAR_PREVIEW_POINTS
        center_distance = abs(angle - center * bin_width)
        previous = bins.get(index)
        if previous is None or center_distance < previous[0]:
            bins[index] = (center_distance, angle, distance)
    return count, [
        ScanPointPayload(x=distance * cos(angle), y=distance * sin(angle))
        for _, angle, distance in bins.values()
    ]


# 按当前时刻缩减剩余时长，并为存在的样本保留正数下界。
def _with_remaining(sample: Sample | None, now: float) -> Sample | None:
    if sample is None:
        return None
    # //Compatible: v1 requires remaining_s > 0 even when the fixed deadline has passed.
    # A sub-millisecond remainder represents expiration without dropping or renewing the sample.
    remaining = max(nextafter(0.0, 1.0), min(sample.remaining_s, sample.expires_at - now))
    return sample.model_copy(update={"remaining_s": remaining})


# 校验源时间戳和坐标系，生成带序号、来源和本地截止时间的样本信息。
def _metadata(
    header: "Header", source_id: str, sequence: int, duration: float = DISPLAY_SECONDS
) -> LocalSensorSample | None:
    stamp = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
    if not 0 < len(header.frame_id) <= 128 or not 0 <= stamp < 10**19:
        return None
    now = monotonic()
    deadline = now + duration
    return LocalSensorSample(
        frame=header.frame_id,
        source_id=source_id,
        sequence=sequence,
        stamp_ns=str(stamp),
        sampled_at=now,
        expires_at=deadline,
        remaining_s=deadline - now,
    )
