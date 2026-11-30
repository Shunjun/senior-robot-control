"""The existing internal motion reference projection; no ROS IDL is duplicated."""

from typing import Literal

from pydantic import BaseModel, ConfigDict, Field

from senior_motion_estimation.fusion import FusionSnapshot
from senior_motion_estimation.sample_types import MotionSample
from vehicle_core.sample_time import SampleTime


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
