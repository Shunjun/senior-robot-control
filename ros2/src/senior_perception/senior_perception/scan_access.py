"""Physical frame identity and independently cached raw/avoidance views."""

from __future__ import annotations

from typing import TYPE_CHECKING, TypeAlias

from senior_perception.learning_record import LearningGeometry
from senior_perception.raw_safety_observation import PredictedReturn, RawSafetyObservation
from senior_perception.self_filter import FilteredObservation
from senior_perception.vision.raw_capture import RawCaptureHeader, capture_from_message

if TYPE_CHECKING:
    from senior_motion_control.motion_core_output import MotionCoreOutput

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


class SensorAccess:
    """Owns sensor access state; context supplies runtime ports."""

    def __init__(self, context: MotionCoreOutput) -> None:
        self.context = context
        self._scan_result_key: ScanIdentity | None = None
        self._scan_results: list[ScanCacheEntry | None] = [None, None]

    def _scan_key(self, raw: RawSafetyObservation) -> ScanIdentity | None:
        """Value identity survives snapshot unpickling; missing metadata only skips reuse."""
        try:
            m = raw.message
            ranges = tuple(m.ranges)
            return (
                capture_from_message(m.raw_capture),
                (m.source_epoch, m.sequence, m.raw_source),
                (raw.stamp, raw.received, raw.received_ros, raw.measurement_steady),
                (self.context.node._body, m.frame_id),
                (m.angle_min, m.angle_increment, m.range_min, m.range_max),
                (m.sensor_x, m.sensor_y, m.sensor_yaw, m.transform_stamp),
                (self.context.profile.length, self.context.profile.width, len(ranges)),
                ranges,
            )
        except (AttributeError, TypeError, ValueError, OverflowError):
            return None
