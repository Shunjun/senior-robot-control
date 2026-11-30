"""Shared settings protocol DTOs."""

from typing import Literal

from pydantic import Field, SerializerFunctionWrapHandler, model_serializer, model_validator

from senior_contracts.base import MAX_SAFE_WEB_INTEGER as _MAX_SAFE_WEB_INTEGER
from senior_contracts.base import OpenBody, StrictModel
from senior_contracts.json_types import serialized_object
from senior_contracts.transport import EnvelopeBase

Level = Literal["DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"]


class DrivingValues(StrictModel):
    low_linear_mps: float = Field(ge=0)
    high_linear_mps: float = Field(ge=0)
    low_angular_rps: float = Field(ge=0)
    high_angular_rps: float = Field(ge=0)
    reverse_linear_mps: float = Field(ge=0)
    # //Compatible: existing settings default when absent.
    degraded_linear_mps: float = Field(default=0.3, ge=0)

    @model_validator(mode="after")
    def ordered(self) -> "DrivingValues":
        if self.low_linear_mps > self.high_linear_mps:
            raise ValueError("low linear speed must not exceed high linear speed")
        return self


class LoggingValues(StrictModel):
    level: Level = "INFO"
    retention_seconds: int = Field(default=604800, ge=3600, le=2592000)
    debug_enabled: bool = False
    debug_restore_seconds: int = Field(default=300, ge=60, le=3600)


class SettingsSnapshot(StrictModel):
    driving: DrivingValues
    logging: LoggingValues
    driving_version: int = Field(default=0, ge=0)
    logging_version: int = Field(default=0, ge=0)
    debug_original_level: Level | None = None
    debug_deadline_utc: float | None = None

    @model_validator(mode="after")
    def debug_consistent(self) -> "SettingsSnapshot":
        metadata = self.debug_original_level is not None and self.debug_deadline_utc is not None
        if self.logging.debug_enabled != metadata:
            raise ValueError("inconsistent debug metadata")
        if not self.logging.debug_enabled and (
            self.debug_original_level is not None or self.debug_deadline_utc is not None
        ):
            raise ValueError("unexpected debug metadata")
        return self


class SettingsCapabilities(StrictModel):
    driving_defaults: DrivingValues
    driving_minimum: DrivingValues
    driving_maximum: DrivingValues
    logging_defaults: LoggingValues
    retention_min_seconds: int = 3600
    retention_max_seconds: int = 2592000
    debug_restore_min_seconds: int = 60
    debug_restore_max_seconds: int = 3600


class SettingsGetData(StrictModel):
    snapshot: SettingsSnapshot
    capabilities: SettingsCapabilities
    can_apply_driving: bool


class SettingsResultData(StrictModel):
    request_id: str
    group: Literal["driving", "logging"]
    reason: str
    snapshot: SettingsSnapshot
    capabilities: SettingsCapabilities


class ApplyParameters(StrictModel):
    request_id: str = Field(min_length=1, max_length=128)
    expected_version: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)


class DrivingApplyPayload(ApplyParameters):
    group: Literal["driving"]
    values: DrivingValues
    restore_defaults: Literal[False] = False


class LoggingApplyPayload(ApplyParameters):
    group: Literal["logging"]
    values: LoggingValues
    restore_defaults: Literal[False] = False


class RestoreValues(OpenBody):
    # //Compatible: restore_defaults ignores values, including prior extension fields.
    pass


class DrivingRestorePayload(ApplyParameters):
    group: Literal["driving"]
    values: DrivingValues | RestoreValues
    restore_defaults: Literal[True]


class LoggingRestorePayload(ApplyParameters):
    group: Literal["logging"]
    values: LoggingValues | RestoreValues
    restore_defaults: Literal[True]


class SettingsEnvelopeBase(EnvelopeBase):
    controller_generation: int | None = Field(default=None, ge=1, le=_MAX_SAFE_WEB_INTEGER)

    @model_serializer(mode="wrap")
    def serialize_context(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value: dict[str, object] = serialized_object(handler(self))
        if self.controller_generation is None:
            value.pop("controller_generation", None)
        return value


class SettingsGetPayload(StrictModel):
    pass


class SettingsResultPayload(StrictModel):
    request_id: str = Field(min_length=1, max_length=128)


class SettingsGetEnvelope(SettingsEnvelopeBase):
    type: Literal["settings.get"]
    payload: SettingsGetPayload


class SettingsResultEnvelope(SettingsEnvelopeBase):
    type: Literal["settings.result"]
    payload: SettingsResultPayload


class SettingsApplyRequest(SettingsEnvelopeBase):
    type: Literal["settings.apply"]
    payload: (
        DrivingApplyPayload | LoggingApplyPayload | DrivingRestorePayload | LoggingRestorePayload
    )
