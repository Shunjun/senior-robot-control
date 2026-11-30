"""Shared manual protocol DTOs."""

from typing import Literal

from pydantic import Field, SerializerFunctionWrapHandler, model_serializer, model_validator

from senior_contracts.base import MAX_SAFE_WEB_INTEGER as _MAX_SAFE_WEB_INTEGER
from senior_contracts.base import StrictModel
from senior_contracts.json_types import serialized_object
from senior_contracts.transport import EnvelopeBase


class EmptyPayload(StrictModel):
    authority_id: str | None = Field(default=None, min_length=1, max_length=128)
    # //Compatible: this optional shape is part of persisted emergency-intent fingerprints.
    gesture: int | None = Field(default=None, ge=1, le=_MAX_SAFE_WEB_INTEGER)

    @model_serializer(mode="wrap")
    def serialize_authority(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value: dict[str, object] = serialized_object(handler(self))
        if self.authority_id is None:
            value.pop("authority_id", None)
        return value


class SimpleEnvelope(EnvelopeBase):
    type: Literal[
        "control.acquire",
        "control.release",
        "drive.stop",
        "safety.estop",
    ]
    payload: EmptyPayload
    controller_generation: int | None = Field(default=None, ge=1, le=_MAX_SAFE_WEB_INTEGER)

    @model_serializer(mode="wrap")
    def serialize_context(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value: dict[str, object] = serialized_object(handler(self))
        if self.controller_generation is None:
            value.pop("controller_generation", None)
        return value

    @model_validator(mode="after")
    def validate_gesture(self) -> "SimpleEnvelope":
        if self.payload.gesture is not None and self.type != "drive.stop":
            raise ValueError("gesture is only supported for drive.stop")
        if self.payload.authority_id is not None and self.type not in {
            "control.release",
            "drive.stop",
        }:
            raise ValueError("authority id is only supported for control.release and drive.stop")
        if (
            self.type == "drive.stop"
            and self.payload.authority_id is not None
            and self.payload.gesture is None
        ):
            raise ValueError("scoped stop requires a gesture")
        if self.controller_generation is not None and self.type not in {
            "control.acquire",
            "control.release",
            "drive.stop",
        }:
            raise ValueError("trusted controller context belongs only to manual requests")
        return self


class ManualIntentPayload(StrictModel):
    authority_id: str = Field(min_length=1, max_length=128)
    gesture: int = Field(ge=1, le=_MAX_SAFE_WEB_INTEGER)
    sequence: int = Field(ge=1, le=_MAX_SAFE_WEB_INTEGER)
    linear: float = Field(ge=-1, le=1)
    turn: float = Field(ge=-1, le=1)
    gear: Literal["low", "high"]


class ManualIntentEnvelope(EnvelopeBase):
    type: Literal["drive.intent"]
    payload: ManualIntentPayload
    controller_generation: int | None = Field(default=None, ge=1, le=_MAX_SAFE_WEB_INTEGER)

    @model_serializer(mode="wrap")
    def serialize_context(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value: dict[str, object] = serialized_object(handler(self))
        if self.controller_generation is None:
            value.pop("controller_generation", None)
        return value


class RecoveryPayload(StrictModel):
    revision: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)


class RecoveryEnvelope(EnvelopeBase):
    type: Literal["safety.estop.reset", "safety.fault.recover"]
    payload: RecoveryPayload


class PreparedAuthorityPayload(StrictModel):
    authority_id: str = Field(min_length=1, max_length=128)
    state: Literal["prepared", "active", "closed"]


class ControlAcquireRequest(SimpleEnvelope):
    type: Literal["control.acquire"]


class ControlReleaseRequest(SimpleEnvelope):
    type: Literal["control.release"]


class DriveStopRequest(SimpleEnvelope):
    type: Literal["drive.stop"]


class SafetyEstopRequest(SimpleEnvelope):
    type: Literal["safety.estop"]


class EstopResetRequest(EnvelopeBase):
    type: Literal["safety.estop.reset"]
    payload: RecoveryPayload


class FaultRecoverRequest(EnvelopeBase):
    type: Literal["safety.fault.recover"]
    payload: RecoveryPayload
