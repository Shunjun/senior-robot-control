"""The existing internal motion reference projection; no ROS IDL is duplicated."""

from dataclasses import dataclass
from typing import Literal, TypedDict

from pydantic import BaseModel, ConfigDict, Field
from typing_extensions import NotRequired

from senior_motion_estimation.estimator import (
    AxisEstimate,
    MotionEstimate,
    MotionPath,
    MotionPathSegment,
    Origin,
)
from senior_motion_estimation.feedback import Feedback
from senior_motion_estimation.fusion import FusionSnapshot
from senior_motion_estimation.sample_types import MotionSample
from vehicle_core.sample_time import SampleTime, StampInterval
from vehicle_core.values import Pose2D


class SourceEpoch(BaseModel):
    model_config = ConfigDict(strict=True, extra="forbid")
    boot_id: str
    generation: int


class ReferencePose(BaseModel):
    model_config = ConfigDict(strict=True, extra="forbid", allow_inf_nan=False)
    time: SampleTime
    sequence: int
    received_ros: float
    received_steady: float
    epoch: str
    x: float
    y: float
    yaw: float


class PoseTimeFields(TypedDict):
    stamp_ns: int
    received_ros_ns: int
    received_steady_ns: int
    sample_steady_ns: int
    clock_generation: int


class LegacyPoseHistory(TypedDict):
    time: PoseTimeFields
    epoch: str
    x: float
    y: float
    yaw: float
    sequence: NotRequired[int]
    received_ros: NotRequired[float]
    received_steady: NotRequired[float]


@dataclass(frozen=True)
class HistoryPose:
    """Only the facts needed for interpolation; this view never grants admission."""

    time: SampleTime
    epoch: str
    x: float
    y: float
    yaw: float


PoseHistory = ReferencePose | LegacyPoseHistory


class ReferenceAverage(TypedDict):
    vx: float
    vy: float | None
    wz: float


class ReferenceBrief(TypedDict):
    mode: str
    average: ReferenceAverage


class ReferenceHealth(TypedDict):
    source: str
    ready: bool
    epoch: str
    valid_until_steady: float


class MotionReference(ReferenceBrief):
    start_steady: float
    end_steady: float
    computed_ros: float
    estimate_kind: Literal["current_prediction"]
    source_health: list[ReferenceHealth]


InputReference = tuple[ReferenceBrief, Feedback | None, Feedback | None]


# //Compatible: the pre-existing local snapshot input retains its dictionary shape.
class LegacyMotionSample(TypedDict):
    epoch: str
    sequence: int
    time: NotRequired[PoseTimeFields]
    first_time: NotRequired[PoseTimeFields]
    last_time: NotRequired[PoseTimeFields]
    values: NotRequired[tuple[float, ...] | list[float]]
    delta: NotRequired["PoseRecord"]
    quality: NotRequired[float]
    status: NotRequired[str]


class LegacyMotionSource(TypedDict):
    source: str
    sample: LegacyMotionSample


class LegacyMotionPacket(TypedDict, total=False):
    sources: list[LegacyMotionSource]
    poses: list[PoseHistory]


def history_pose(row: PoseHistory) -> ReferencePose | HistoryPose:
    if isinstance(row, ReferencePose):
        return row
    # //Compatible: historical local dictionaries retain SampleTime's original validation.
    fields = row["time"]
    if set(fields) != set(PoseTimeFields.__annotations__):
        raise TypeError("pose history time fields differ from SampleTime")
    time = SampleTime(
        stamp_ns=fields["stamp_ns"],
        received_ros_ns=fields["received_ros_ns"],
        received_steady_ns=fields["received_steady_ns"],
        sample_steady_ns=fields["sample_steady_ns"],
        clock_generation=fields["clock_generation"],
    )
    return HistoryPose(time, row["epoch"], row["x"], row["y"], row["yaw"])


def history_sequence(row: PoseHistory) -> int:
    # //Compatible: ingestion requires sequence even though interpolation does not.
    return row.sequence if isinstance(row, ReferencePose) else row["sequence"]


class ReferenceSource(BaseModel):
    model_config = ConfigDict(strict=True, extra="forbid", allow_inf_nan=True)
    source: str
    ready: bool
    sample: MotionSample
    valid_until_steady: float


class ReferenceSnapshot(BaseModel):
    # Undefined statistical values were already serialized as null by this diagnostic owner.
    model_config = ConfigDict(
        strict=True,
        extra="forbid",
        allow_inf_nan=True,
        ser_json_inf_nan="null",
        populate_by_name=True,
    )
    schema_version: Literal[1] = Field(alias="schema")
    boot_id: str
    sequence: int
    sampled_steady: float
    sampled_ros: float
    reference: FusionSnapshot
    poses: list[ReferencePose]
    sources: list[ReferenceSource]


# //Compatible: explicit dictionary projection for the old local report() API.
class IntervalRecord(TypedDict):
    start_ns: int
    end_ns: int


class PoseRecord(TypedDict):
    x: float
    y: float
    yaw: float


class OriginRecord(TypedDict):
    family: str
    epoch: str
    sequence: int
    time: PoseTimeFields


class AxisRecord(TypedDict):
    value: float | None
    observed: bool
    confidence: float
    sources: tuple[str, ...]
    roots: tuple[OriginRecord, ...]
    band: str
    reason: str
    error: float | None
    independent: bool
    deadline_steady: float
    prediction_error: float
    support_start_steady: float | None
    support_end_steady: float | None
    observation_age_s: float | None


class PathSegmentRecord(TypedDict):
    interval: IntervalRecord
    start_host_steady: float
    end_host_steady: float
    axes: tuple[AxisRecord, AxisRecord, AxisRecord]
    independent_axes: tuple[AxisRecord, AxisRecord, AxisRecord] | None
    delta: PoseRecord | None
    independent_delta: PoseRecord | None


class PathRecord(TypedDict):
    path_id: str
    stamp_ns: int
    host_steady: float
    segments: tuple[PathSegmentRecord, ...]
    current_axes: tuple[AxisRecord, AxisRecord, AxisRecord]
    current_independent_axes: tuple[AxisRecord, AxisRecord, AxisRecord] | None


class MotionEstimateRecord(TypedDict):
    vx: AxisRecord
    vy: AxisRecord
    wz: AxisRecord
    computed_ros: float
    computed_steady: float
    generation: int
    independent_axes: tuple[AxisRecord, AxisRecord] | None
    stamp_ns: int | None
    measurement_interval: IntervalRecord | None
    measurement_host_steady: float | None
    path: PathRecord | None


def _time_record(value: SampleTime) -> PoseTimeFields:
    return {
        "stamp_ns": value.stamp_ns,
        "received_ros_ns": value.received_ros_ns,
        "received_steady_ns": value.received_steady_ns,
        "sample_steady_ns": value.sample_steady_ns,
        "clock_generation": value.clock_generation,
    }


def _interval_record(value: StampInterval) -> IntervalRecord:
    return {"start_ns": value.start_ns, "end_ns": value.end_ns}


def _pose_record(value: Pose2D) -> PoseRecord:
    return {"x": value.x, "y": value.y, "yaw": value.yaw}


def _origin_record(value: Origin) -> OriginRecord:
    return {
        "family": value.family,
        "epoch": value.epoch,
        "sequence": value.sequence,
        "time": _time_record(value.time),
    }


def _axis_record(value: AxisEstimate) -> AxisRecord:
    return {
        "value": None if value.value is None else value.value,
        "observed": value.observed,
        "confidence": value.confidence,
        "sources": value.sources,
        "roots": tuple(_origin_record(item) for item in value.roots),
        "band": value.band,
        "reason": value.reason,
        "error": None if value.error is None else value.error,
        "independent": value.independent,
        "deadline_steady": value.deadline_steady,
        "prediction_error": value.prediction_error,
        "support_start_steady": None
        if value.support_start_steady is None
        else value.support_start_steady,
        "support_end_steady": None
        if value.support_end_steady is None
        else value.support_end_steady,
        "observation_age_s": None if value.observation_age_s is None else value.observation_age_s,
    }


def _segment_record(value: MotionPathSegment) -> PathSegmentRecord:
    return {
        "interval": _interval_record(value.interval),
        "start_host_steady": value.start_host_steady,
        "end_host_steady": value.end_host_steady,
        "axes": (
            _axis_record(value.axes[0]),
            _axis_record(value.axes[1]),
            _axis_record(value.axes[2]),
        ),
        "independent_axes": None
        if value.independent_axes is None
        else (
            _axis_record(value.independent_axes[0]),
            _axis_record(value.independent_axes[1]),
            _axis_record(value.independent_axes[2]),
        ),
        "delta": None if value.delta is None else _pose_record(value.delta),
        "independent_delta": None
        if value.independent_delta is None
        else _pose_record(value.independent_delta),
    }


def _path_record(value: MotionPath) -> PathRecord:
    return {
        "path_id": value.path_id,
        "stamp_ns": value.stamp_ns,
        "host_steady": value.host_steady,
        "segments": tuple(_segment_record(item) for item in value.segments),
        "current_axes": (
            _axis_record(value.current_axes[0]),
            _axis_record(value.current_axes[1]),
            _axis_record(value.current_axes[2]),
        ),
        "current_independent_axes": None
        if value.current_independent_axes is None
        else (
            _axis_record(value.current_independent_axes[0]),
            _axis_record(value.current_independent_axes[1]),
            _axis_record(value.current_independent_axes[2]),
        ),
    }


def estimate_record(value: MotionEstimate) -> MotionEstimateRecord:
    return {
        "vx": _axis_record(value.vx),
        "vy": _axis_record(value.vy),
        "wz": _axis_record(value.wz),
        "computed_ros": value.computed_ros,
        "computed_steady": value.computed_steady,
        "generation": value.generation,
        "independent_axes": None
        if value.independent_axes is None
        else (_axis_record(value.independent_axes[0]), _axis_record(value.independent_axes[1])),
        "stamp_ns": None if value.stamp_ns is None else value.stamp_ns,
        "measurement_interval": None
        if value.measurement_interval is None
        else _interval_record(value.measurement_interval),
        "measurement_host_steady": None
        if value.measurement_host_steady is None
        else value.measurement_host_steady,
        "path": None if value.path is None else _path_record(value.path),
    }
