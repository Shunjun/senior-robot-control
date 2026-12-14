"""Independent, display-only local sensor observations."""

from collections.abc import Callable
from math import atan2, floor, hypot, isfinite, nextafter, tau
from secrets import token_hex
from time import monotonic
from typing import TYPE_CHECKING, TypeVar

import numpy as np
from numpy.typing import NDArray
from pydantic import TypeAdapter, ValidationError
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
YAW_DISPLAY_SECONDS = 1.0
Sample = TypeVar("Sample", bound=LocalSensorSample)


ScanPoints = NDArray[np.float64]
_point_list = TypeAdapter(list[ScanPointPayload])


def preview_payload(points: ScanPoints) -> list[ScanPointPayload]:
    """Validate only the final coordinates sent to the display."""
    return _point_list.validate_python([{"x": x, "y": y} for x, y in points.tolist()])


class Telemetry:
    """Retain independent sensor samples and lazily build the latest scan preview."""

    def __init__(
        self,
        project_scan: Callable[[str, ScanPoints], tuple[str, ScanPoints] | None] | None = None,
    ) -> None:
        self._project_scan = project_scan
        self._odom_source = token_hex(32)
        self._lidar_source = token_hex(32)
        self._odometry: LocalOdometry | None = None
        self.wheel_linear_mps: float | None = None
        self._scan: tuple[LocalSensorSample, LaserScan] | None = None
        self._lidar: LocalLidar | None = None
        self._vehicle_telemetry: VehicleTelemetry | None = None
        self._yaw_source: str | None = None
        self._yaw_stamp_ns = 0
        self._yaw_deadline = 0.0

    @property
    def vehicle_telemetry(self) -> VehicleTelemetry | None:
        """Heartbeats can outlive the last sweep. Expire only its gyro reading."""
        sample = self._vehicle_telemetry
        if sample is None or sample.imu_yaw is None:
            return sample
        if int(sample.imu_yaw.stamp_ns) < self._yaw_stamp_ns or monotonic() >= self._yaw_deadline:
            return sample.model_copy(update={"imu_yaw": None})
        return sample

    def observe_vehicle_telemetry(self, message: "String") -> None:
        """Several sweeps may share the same gyro stamp and its original deadline."""
        try:
            sample = VehicleTelemetry.model_validate_json(message.data)
        except ValidationError:
            return
        if sample.imu_yaw is not None:
            stamp = int(sample.imu_yaw.stamp_ns)
            if sample.source_id != self._yaw_source or stamp > self._yaw_stamp_ns:
                self._yaw_source = sample.source_id
                self._yaw_stamp_ns = stamp
                self._yaw_deadline = monotonic() + YAW_DISPLAY_SECONDS
        self._vehicle_telemetry = sample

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

    def observe_scan(self, message: "LaserScan") -> None:
        """Retain the latest scan without projecting its preview points yet."""
        sequence = self._scan[0].sequence + 1 if self._scan else 1
        sample = _metadata(message.header, self._lidar_source, sequence, LIDAR_DISPLAY_SECONDS)
        if sample is not None:
            self._scan = (sample, message)
            self._lidar = None

    def has_recent_scan(self) -> bool:
        return self._scan is not None and self._scan[0].expires_at > monotonic()

    def snapshot(self) -> LocalObservations | None:
        """Build or reuse the preview, retaining the deadlines of both samples."""
        if self._scan is not None and self._lidar is None:
            sample, message = self._scan
            _, points = scan_preview(message)
            projected = self._project_scan(sample.frame, points) if self._project_scan else None
            frame, points = projected or (sample.frame, points)
            self._lidar = LocalLidar(
                **sample.model_dump(exclude={"frame"}), frame=frame, points=preview_payload(points)
            )
        if self._odometry is None and self._lidar is None:
            return None

        now = monotonic()
        return LocalObservations(
            odometry=_with_remaining(self._odometry, now),
            lidar=_with_remaining(self._lidar, now),
        )


def scan_preview(message: "LaserScan") -> tuple[int, ScanPoints]:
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
    if not bins:
        return count, np.empty((0, 2))
    _, angles, distances = np.asarray(list(bins.values()), dtype=np.float64).T
    points = np.column_stack((np.cos(angles), np.sin(angles)))
    points *= distances[:, None]
    return count, points


def _with_remaining(sample: Sample | None, now: float) -> Sample | None:
    if sample is None:
        return None
    # //Compatible: v1 requires remaining_s > 0 even when the fixed deadline has passed.
    # A sub-millisecond remainder represents expiration without dropping or renewing the sample.
    remaining = max(nextafter(0.0, 1.0), min(sample.remaining_s, sample.expires_at - now))
    return sample.model_copy(update={"remaining_s": remaining})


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
