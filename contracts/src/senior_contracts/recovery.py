"""Canonical fixed module recovery messages, shared across control and service lanes."""

from typing import Annotated, Literal, Protocol

from pydantic import Field, model_validator

from senior_contracts.base import MAX_SAFE_WEB_INTEGER as _MAX_SAFE_WEB_INTEGER
from senior_contracts.base import StrictModel
from senior_contracts.settings import SettingsEnvelopeBase

RecoveryModuleId = Literal[
    "chassis_driver",
    "lidar_driver",
    "camera_capture",
    "camera_jpeg",
    "camera_depth_compressed",
    "motion_receiver",
    "sensor_receiver",
    "motion_stack",
    "adapter",
    "mapping_runtime",
]
RecoveryPhase = Literal[
    "idle",
    "starting",
    "healthy",
    "waiting",
    "backoff",
    "failed",
    "exhausted",
    "cleanup_blocked",
]
RecoveryBlockReason = Literal[
    "not_failed",
    "in_progress",
    "cleanup_unproven",
    "provider_unavailable",
    "permanent_failure",
    "ledger_unavailable",
]
RecoveryIdentity = Annotated[str, Field(min_length=1, max_length=32, pattern=r"^[a-zA-Z0-9_-]+$")]


class ModuleRecoveryState(StrictModel):
    module_id: RecoveryModuleId
    phase: RecoveryPhase
    retries_used: int = Field(ge=0, le=3)
    retry_limit: Literal[3] = 3
    owner_epoch: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)
    state_revision: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)
    failure_id: RecoveryIdentity | None = None
    root_cause_module: RecoveryModuleId | None = None
    last_error_at: float | None = None
    reason: str = Field(default="", max_length=24)
    can_restart: bool
    restart_block_reason: RecoveryBlockReason | None = None


class ModuleRecoverySnapshot(StrictModel):
    service_run_id: RecoveryIdentity
    capability: Literal["module.recovery.v1"] = "module.recovery.v1"
    modules: list[ModuleRecoveryState] = Field(max_length=10)

    @model_validator(mode="after")
    def unique_modules(self) -> "ModuleRecoverySnapshot":
        if len({row.module_id for row in self.modules}) != len(self.modules):
            raise ValueError("duplicate recovery module")
        return self


class ModuleRestartBody(StrictModel):
    module_id: RecoveryModuleId
    restart_id: RecoveryIdentity
    expected_service_run_id: RecoveryIdentity
    expected_owner_epoch: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)
    expected_state_revision: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)


class ModuleRestartReceipt(StrictModel):
    restart_id: RecoveryIdentity
    module_id: RecoveryModuleId
    service_run_id: RecoveryIdentity
    status: Literal["accepted"] = "accepted"
    state_revision: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)


class ModuleRestartQuery(StrictModel):
    restart_id: RecoveryIdentity


class ModuleRestartResult(StrictModel):
    receipt: ModuleRestartReceipt
    status: Literal["pending", "recovered", "exhausted", "cleanup_blocked", "canceled"]
    state: ModuleRecoveryState


class ModuleStatusBody(StrictModel):
    pass


class ModuleRecoveryPort(Protocol):
    async def status(self) -> ModuleRecoverySnapshot: ...
    async def restart(self, body: ModuleRestartBody) -> ModuleRestartReceipt: ...
    async def result(self, restart_id: str) -> ModuleRestartResult: ...


class ModuleStatusEnvelope(SettingsEnvelopeBase):
    type: Literal["module.status"]
    payload: ModuleStatusBody


class ModuleRestartEnvelope(SettingsEnvelopeBase):
    type: Literal["module.restart"]
    payload: ModuleRestartBody


class ModuleRestartStatusEnvelope(SettingsEnvelopeBase):
    type: Literal["module.restart.status"]
    payload: ModuleRestartQuery
