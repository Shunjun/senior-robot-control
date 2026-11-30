"""Settings wire adapter; the service remains the sole policy and persistence owner."""

# //Compatible: public forwarding imports retain their original names.
import time
from typing import TYPE_CHECKING, overload

from senior_contracts.settings import (
    SettingsApplyRequest,
    SettingsGetData,
    SettingsGetEnvelope,
    SettingsResultData,
    SettingsResultEnvelope,
)

from vehicle_manager.agent.state_ports import StatePort as IpcState
from vehicle_manager.agent.state_ports import StateReading as RuntimeState
from vehicle_manager.settings.service import RuntimeCheck, SettingsService

SettingsEnvelope = SettingsApplyRequest | SettingsGetEnvelope | SettingsResultEnvelope


if TYPE_CHECKING:
    from vehicle_manager.tasks.lifecycle_store import LifecycleStore


class SettingsRuntime:
    def __init__(self, state: IpcState, tasks: "LifecycleStore", *, error: type[Exception]) -> None:
        self._error = error
        self.state, self.tasks = state, tasks
        self.live: RuntimeState | None = None
        self.executing = True

    async def refresh(self) -> None:
        self.live, self.executing = None, True
        try:
            live = await self.state.read()
            executing = False
            for identity in await self.tasks.instances(active_only=True):
                task = await self.tasks.load(identity)
                if task.phase != "paused" or task.pending is not None:
                    executing = True
            self.executing, self.live = executing, live
        except self._error:
            pass

    def check(self) -> RuntimeCheck:
        live = self.live
        now = time.monotonic()
        runtime = live.motion_runtime if live else None
        if (
            runtime is None
            or runtime.evidence_stamp_steady is None
            or runtime.evidence_deadline_steady is None
            or not runtime.evidence_stamp_steady <= now < runtime.evidence_deadline_steady
        ):
            return RuntimeCheck()
        assert live is not None
        authority = live.manual_authority
        return RuntimeCheck(
            stationary=runtime.stationary,
            executing_motion_task=self.executing or runtime.mode == "task",
            manual_active=live.manual_driving
            or bool(authority and authority.state in {"prepared", "active"}),
        )


@overload
async def settings_command(
    service: SettingsService, envelope: SettingsApplyRequest
) -> SettingsResultData: ...


@overload
async def settings_command(
    service: SettingsService, envelope: SettingsResultEnvelope
) -> SettingsResultData | None: ...


@overload
async def settings_command(
    service: SettingsService, envelope: SettingsGetEnvelope
) -> SettingsGetData: ...


async def settings_command(
    service: SettingsService, envelope: SettingsEnvelope
) -> SettingsGetData | SettingsResultData | None:
    if isinstance(envelope, SettingsApplyRequest):
        result = await service.apply(envelope.payload)
        return result
    if isinstance(envelope, SettingsResultEnvelope):
        stored = await service.result(envelope.payload.request_id)
        return stored
    snapshot = await service.get()
    async with service.runtime.lock:
        await service.runtime.refresh()
        runtime = service.runtime.check()
        allowed = (
            runtime.stationary and not runtime.executing_motion_task and not runtime.manual_active
        )
    return SettingsGetData(
        snapshot=snapshot, capabilities=service.capabilities, can_apply_driving=allowed
    )
