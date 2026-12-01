"""Physical frame identity and independently cached raw/avoidance views."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import TypeAlias

from senior_perception.learning_record import LearningGeometry
from senior_perception.raw_safety_observation import PredictedReturn, RawSafetyObservation
from senior_perception.self_filter import FilteredObservation
from senior_perception.vision.raw_capture import RawCaptureHeader, capture_from_message

ScanIdentity: TypeAlias = tuple[
    RawCaptureHeader,
    tuple[str, int, str],
    tuple[float, float, float, float],
    tuple[str, str],
    tuple[float, float, float, float],
    tuple[float, float, float, float],
    tuple[float, float, int],
    tuple[float, ...],
]
FilterIdentity: TypeAlias = tuple[
    bool, LearningGeometry | None, tuple[int, str, LearningGeometry] | None
]
ScanCacheEntry: TypeAlias = tuple[
    tuple[PredictedReturn, ...], FilteredObservation, FilterIdentity, FilteredObservation
]


@dataclass(frozen=True)
class SensorAccessPorts:
    """Read current frame and dimensions only when computing a cache key."""

    get_body_frame: Callable[[], str]
    get_dimensions: Callable[[], tuple[float, float]]


class SensorAccess:
    """Owns sensor access state; composition supplies read-only runtime ports."""

    def __init__(self, ports: SensorAccessPorts) -> None:
        self.ports = ports
        self._scan_result_key: ScanIdentity | None = None
        self._scan_results: list[ScanCacheEntry | None] = [None, None]

    def _scan_key(self, raw: RawSafetyObservation) -> ScanIdentity | None:
        """Value identity survives snapshot unpickling; missing metadata only skips reuse."""
        try:
            m = raw.message
            ranges = tuple(m.ranges)
            length, width = self.ports.get_dimensions()
            return (
                capture_from_message(m.raw_capture),
                (m.source_epoch, m.sequence, m.raw_source),
                (raw.stamp, raw.received, raw.received_ros, raw.measurement_steady),
                (self.ports.get_body_frame(), m.frame_id),
                (m.angle_min, m.angle_increment, m.range_min, m.range_max),
                (m.sensor_x, m.sensor_y, m.sensor_yaw, m.transform_stamp),
                (length, width, len(ranges)),
                ranges,
            )
        except (AttributeError, TypeError, ValueError, OverflowError):
            return None
