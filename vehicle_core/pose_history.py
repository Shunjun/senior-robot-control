"""Measured pose history facts shared without estimation or control ownership."""

from dataclasses import dataclass
from typing import TypedDict

from pydantic import BaseModel, ConfigDict
from typing_extensions import NotRequired

from vehicle_core.sample_time import SampleTime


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
