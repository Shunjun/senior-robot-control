"""Manual stationary gyro measurement and device-bound local records."""

import json
import math
import os
import statistics
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path

WHEEL_TOLERANCE = 0.005
ODOM_MAX_GAP = 0.5


def _text(value: str) -> None:
    if not isinstance(value, str) or not value.strip():
        raise ValueError("calibration identity fields must be nonempty strings")


@dataclass(frozen=True)
class Calibration:
    """Version one record; angular statistics are all in rad/s."""

    robot_id: str
    source_topic: str
    frame_id: str
    bias_z_rad_s: float
    sample_count: int
    duration_seconds: float
    stamp_span_seconds: float
    receipt_span_seconds: float
    minimum_rad_s: float
    maximum_rad_s: float
    stddev_rad_s: float
    version: int = 1

    def __post_init__(self) -> None:
        for value in (self.robot_id, self.source_topic, self.frame_id):
            _text(value)
        if type(self.version) is not int or self.version != 1:
            raise ValueError("unsupported calibration version")
        if type(self.sample_count) is not int or self.sample_count < 2:
            raise ValueError("invalid calibration sample count")
        for value in (
            self.bias_z_rad_s,
            self.duration_seconds,
            self.stamp_span_seconds,
            self.receipt_span_seconds,
            self.minimum_rad_s,
            self.maximum_rad_s,
            self.stddev_rad_s,
        ):
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError("calibration values must be finite numbers")
        if self.duration_seconds <= 0 or self.stddev_rad_s < 0:
            raise ValueError("invalid calibration duration or spread")
        if self.sample_count < math.ceil(10 * self.duration_seconds):
            raise ValueError("insufficient calibration samples")
        if min(self.stamp_span_seconds, self.receipt_span_seconds) < 0.9 * self.duration_seconds:
            raise ValueError("insufficient calibration coverage")
        if not self.minimum_rad_s <= self.bias_z_rad_s <= self.maximum_rad_s:
            raise ValueError("bias outside recorded sample range")


def load_calibration(
    path: Path,
    *,
    robot_id: str,
    source_topic: str,
    frame_id: str,
) -> Calibration:
    """Read a record only for the requested vehicle, topic and observed IMU frame."""
    record = Calibration(**json.loads(path.read_text(encoding="utf-8")))
    if (record.robot_id, record.source_topic, record.frame_id) != (
        robot_id,
        source_topic,
        frame_id,
    ):
        raise ValueError("calibration vehicle/topic/frame mismatch; recalibration required")
    return record


def save_calibration(path: Path, record: Calibration) -> None:
    """Atomically replace a record after complete successful measurement."""
    data = json.dumps(asdict(record), allow_nan=False, indent=2) + "\n"
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=path.parent, delete=False
        ) as stream:
            temporary = Path(stream.name)
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


class StationaryCapture:
    """Bounded manual measurement, using host receipt time and independent ROS stamps."""

    def __init__(
        self,
        *,
        robot_id: str,
        source_topic: str,
        duration: float,
        started: float,
        expected_frame_id: str | None = None,
    ) -> None:
        _text(robot_id)
        _text(source_topic)
        if not math.isfinite(duration) or duration <= 0 or not math.isfinite(started):
            raise ValueError("duration must be finite and positive")
        if expected_frame_id is not None:
            _text(expected_frame_id)
        self.robot_id = robot_id
        self.source_topic = source_topic
        self.duration = duration
        self.started = started
        self.frame_id = expected_frame_id
        self._last_odom: float | None = None
        self._odom_stamp: int | None = None
        self._last_imu_stamp: int | None = None
        self._samples: list[tuple[int, float, float]] = []
        self._failure: str | None = None

    def _reject(self, reason: str) -> None:
        self._failure = reason
        raise ValueError(reason)

    def observe_odometry(
        self, *, stamp_ns: int, linear: float, angular: float, received: float
    ) -> None:
        """Abort immediately on wheel motion; duplicate stamps never renew freshness."""
        if not all(math.isfinite(value) for value in (linear, angular)):
            self._reject("nonfinite wheel feedback")
        if abs(linear) > WHEEL_TOLERANCE or abs(angular) > WHEEL_TOLERANCE:
            self._reject("wheels moved during calibration")
        if self._odom_stamp is not None and stamp_ns <= self._odom_stamp:
            return
        if self._last_odom is None:
            self.started = received
        elif received - self._last_odom > ODOM_MAX_GAP:
            self._reject("wheel odometry coverage gap exceeds 0.5 seconds")
        self._odom_stamp = stamp_ns
        self._last_odom = received

    def observe_imu(self, *, stamp_ns: int, frame_id: str, gyro_z: float, received: float) -> None:
        """Collect distinct finite stamped Z rates while fresh stationary wheels arrive."""
        if self._last_odom is None:
            return
        if received - self._last_odom > ODOM_MAX_GAP:
            self._reject("wheel odometry is not recent")
        if not isinstance(frame_id, str) or not frame_id.strip():
            self._reject("IMU frame is empty")
        if self.frame_id is not None and frame_id != self.frame_id:
            self._reject("IMU frame changed or does not match expected frame")
        if not math.isfinite(gyro_z):
            self._reject("nonfinite IMU Z angular velocity")
        if self._last_imu_stamp is not None and stamp_ns <= self._last_imu_stamp:
            return
        self.frame_id = frame_id
        self._last_imu_stamp = stamp_ns
        self._samples.append((stamp_ns, received, gyro_z))

    def finish(self, *, received: float) -> Calibration:
        """Return a qualified median estimate or raise without writing any file."""
        if self._failure is not None:
            raise ValueError(self._failure)
        if received - self.started < self.duration:
            raise ValueError("requested measurement duration has not elapsed")
        if self._last_odom is None or received - self._last_odom > ODOM_MAX_GAP:
            raise ValueError("wheel odometry is not recent")
        if len(self._samples) < max(2, math.ceil(10 * self.duration)):
            raise ValueError("insufficient independent IMU samples")
        first, last = self._samples[0], self._samples[-1]
        values = [sample[2] for sample in self._samples]
        assert self.frame_id is not None
        return Calibration(
            robot_id=self.robot_id,
            source_topic=self.source_topic,
            frame_id=self.frame_id,
            bias_z_rad_s=statistics.median(values),
            sample_count=len(values),
            duration_seconds=self.duration,
            stamp_span_seconds=(last[0] - first[0]) / 1e9,
            receipt_span_seconds=last[1] - first[1],
            minimum_rad_s=min(values),
            maximum_rad_s=max(values),
            stddev_rad_s=statistics.pstdev(values),
        )
