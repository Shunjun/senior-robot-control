"""Shared learning protocol DTOs."""

from typing import Literal

from pydantic import Field, model_validator

from senior_contracts.base import MAX_SAFE_WEB_INTEGER as _MAX_SAFE_WEB_INTEGER
from senior_contracts.base import StrictModel
from senior_contracts.settings import SettingsEnvelopeBase


class LearningStartPayload(StrictModel):
    expected_active_revision: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)
    expected_authority_id: str | None = Field(min_length=1, max_length=128)


class LearningStatusPayload(StrictModel):
    attempt_id: str | None = Field(default=None, pattern=r"^[0-9a-f]{32}$")
    start_request_id: str | None = Field(default=None, min_length=1, max_length=128)

    @model_validator(mode="after")
    def one_identity(self) -> "LearningStatusPayload":
        if self.attempt_id is not None and self.start_request_id is not None:
            raise ValueError("learning_query_identity")
        return self


class LearningStartEnvelope(SettingsEnvelopeBase):
    type: Literal["learning.start"]
    payload: LearningStartPayload


class LearningStatusEnvelope(SettingsEnvelopeBase):
    type: Literal["learning.status"]
    payload: LearningStatusPayload


class LearningStartReceipt(StrictModel):
    start_request_id: str = Field(min_length=1, max_length=128)
    attempt_id: str = Field(pattern=r"^[0-9a-f]{32}$")
    state: Literal["accepted", "busy"]


class LearningActiveModel(StrictModel):
    attempt_id: str = Field(pattern=r"^[0-9a-f]{32}$")
    model_id: str = Field(pattern=r"^[0-9a-f]{32}$")
    point_count: int = Field(ge=0, le=2048)


class LearningStatus(StrictModel):
    run_id: str = Field(pattern=r"^[0-9a-f]{32}$")
    active_revision: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)
    active_model: LearningActiveModel | None
    attempt_id: str = Field(pattern=r"^[0-9a-f]{32}$")
    phase: str = Field(min_length=1, max_length=64)
    reason: str = Field(max_length=256)
    motion_complete: bool
    capture_complete: bool
    compute_complete: bool
    durable: bool
    can_start: bool
    cannot_start_reason: str | None = Field(max_length=256)
