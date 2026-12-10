"""Manual ten-second IMU measurement jobs; saved never means applied."""

from typing import Literal

from pydantic import Field, model_validator

from senior_contracts.base import MAX_SAFE_WEB_INTEGER, StrictModel
from senior_contracts.settings import SettingsEnvelopeBase


class ImuCalibrationStartPayload(StrictModel):
    job_id: str = Field(min_length=1, max_length=128)


class ImuCalibrationStatusPayload(StrictModel):
    job_id: str | None = Field(default=None, min_length=1, max_length=128)


class ImuCalibrationStartEnvelope(SettingsEnvelopeBase):
    type: Literal["imu.calibration.start"]
    payload: ImuCalibrationStartPayload


class ImuCalibrationStatusEnvelope(SettingsEnvelopeBase):
    type: Literal["imu.calibration.status"]
    payload: ImuCalibrationStatusPayload


class ImuCalibrationSummary(StrictModel):
    sample_count: int = Field(ge=100, le=MAX_SAFE_WEB_INTEGER)
    bias_z_rad_s: float


class ImuCalibrationStatus(StrictModel):
    job_id: str | None = Field(default=None, min_length=1, max_length=128)
    state: Literal["idle", "waiting", "sampling", "saved", "failed", "interrupted", "unknown"]
    duration_seconds: Literal[10] = 10
    reason: (
        Literal["busy", "sampling_failed", "storage_failed", "worker_failed", "service_interrupted"]
        | None
    ) = None
    summary: ImuCalibrationSummary | None = None
    # //Compatible: old false responses remain valid; deploy readers before this writer.
    applied: bool = False

    @model_validator(mode="after")
    def consistent(self) -> "ImuCalibrationStatus":
        if self.applied and self.state != "saved":
            raise ValueError("only a saved IMU result can be confirmed applied")
        if (self.state == "saved") != (self.summary is not None):
            raise ValueError("IMU summary belongs only to a saved result")
        if (self.state == "idle") != (self.job_id is None):
            raise ValueError("only idle has no job identity")
        if self.state in {"failed", "interrupted"} and self.reason in {None, "busy"}:
            raise ValueError("failed IMU job requires a failure reason")
        if self.state == "saved" and self.reason is not None:
            raise ValueError("saved IMU job cannot have a failure reason")
        if self.state in {"waiting", "sampling", "unknown"} and self.reason not in {None, "busy"}:
            raise ValueError("active/unknown IMU job cannot carry a terminal failure reason")
        if self.state == "idle" and self.reason is not None:
            raise ValueError("idle IMU status has no failure reason")
        return self
