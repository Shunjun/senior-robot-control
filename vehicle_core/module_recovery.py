"""Service-owned retry accounting and durable recovery evidence."""

import math
import os
import stat
import threading
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Literal, get_args

from pydantic import Field, TypeAdapter, model_validator
from senior_contracts.wire import (
    ModuleRecoverySnapshot,
    ModuleRecoveryState,
    ModuleRestartBody,
    ModuleRestartReceipt,
    ModuleRestartResult,
    RecoveryBlockReason,
    RecoveryIdentity,
    RecoveryModuleId,
    RecoveryPhase,
    StrictModel,
)

MODULES: tuple[RecoveryModuleId, ...] = get_args(RecoveryModuleId)


class AttemptPermit(StrictModel):
    allowed: bool
    service_run_id: str
    owner_epoch: int
    state_revision: int
    retry_after: float = 0.0


@dataclass
class _Budget:
    state: ModuleRecoveryState
    retry_required: bool = False
    # Resume this same-run phase if the failed owner's cleanup is later confirmed.
    blocked_phase: RecoveryPhase | None = None


# //Compatible: validate v1 module rows before extracting cleanup evidence.
class _LegacyBudget(StrictModel):
    state: ModuleRecoveryState
    started: bool = False
    retry_required: bool = False
    blocked_phase: RecoveryPhase | None = None

    @model_validator(mode="after")
    def consistent_budget(self) -> "_LegacyBudget":
        state = self.state
        if state.retries_used and not self.started:
            raise ValueError("retry budget lacks a first attempt")
        if (
            state.phase in {"starting", "healthy", "backoff", "failed", "exhausted"}
            and not self.started
        ):
            raise ValueError("active state lacks a first attempt")
        if state.phase == "healthy" and (state.retries_used or self.retry_required):
            raise ValueError("healthy state has an unstable budget")
        if state.phase == "exhausted" and (state.retries_used != 3 or not self.retry_required):
            raise ValueError("exhausted state lacks its budget latch")
        if state.phase == "backoff" and not self.retry_required:
            raise ValueError("backoff state lacks its consumed attempt")
        return self


RestartStatus = Literal["pending", "recovered", "exhausted", "cleanup_blocked", "canceled"]


class _Restart(StrictModel):
    body: ModuleRestartBody
    receipt: ModuleRestartReceipt
    status: RestartStatus = "pending"


class OwnedResource(StrictModel):
    module_id: RecoveryModuleId
    pid: int = Field(ge=1, le=2**31 - 1)
    birth: int = Field(ge=1, le=2**64 - 1)
    uid: int = Field(ge=0, le=2**32 - 1)
    group: int = Field(ge=1, le=2**31 - 1)
    service_run_id: RecoveryIdentity


class _Durable(StrictModel):
    version: Literal[2]
    restarts: list[_Restart] = Field(max_length=32)
    resources: list[OwnedResource] = Field(max_length=128)
    unconfirmed_cleanup: list[RecoveryModuleId] = Field(max_length=10)


# //Compatible: v1 tracked runtime state and could predate owned resource tracking.
class _LegacyDurable(StrictModel):
    version: Literal[1] = 1
    modules: list[_LegacyBudget] = Field(max_length=10)
    restarts: list[_Restart] = Field(default_factory=list, max_length=32)
    resources: list[OwnedResource] = Field(default_factory=list, max_length=128)
    # //Compatible: old ledger schemas have no proof that their resource roots were tracked.
    resource_tracking: bool = False

    def migrate(self) -> _Durable:
        if {row.state.module_id for row in self.modules} != set(MODULES):
            raise ValueError("incomplete ledger")
        tracked = {row.module_id for row in self.resources}
        return _Durable(
            version=2,
            restarts=self.restarts,
            resources=self.resources,
            unconfirmed_cleanup=[
                row.state.module_id
                for row in self.modules
                if row.state.phase == "cleanup_blocked"
                or (
                    not self.resource_tracking
                    and row.started
                    and row.state.module_id not in tracked
                )
            ],
        )


# //Compatible: read both formats and persist v2 after successful validation.
_RECOVERY_RECORDS = TypeAdapter(_Durable | _LegacyDurable)


@dataclass(frozen=True)
class ServiceProgress:
    reported_at: float
    received_at: float
    sequence: int
    online_since: float


class RecoveryLedger:
    """Called only by the service's serialized management worker, never ROS ticks.

    Modules share retry budgets throughout one service run. Only restart receipts
    and resource cleanup evidence survive service replacement.
    """

    def __init__(self, path: Path, *, run_id: str, tolerate_corruption: bool = False) -> None:
        self._lock = threading.RLock()
        self.path, self.run_id = path, run_id
        self._owners: dict[RecoveryModuleId, str] = {}
        self._retry_at: dict[RecoveryModuleId, float] = {}
        self._progress: dict[RecoveryModuleId, ServiceProgress] = {}
        self._inflight: set[RecoveryModuleId] = set()
        self._started_at: dict[RecoveryModuleId, float] = {}
        self._resource_checked: dict[RecoveryModuleId, float] = {}
        self._budgets = {
            module: _Budget(
                state=ModuleRecoveryState(
                    module_id=module,
                    phase="idle",
                    retries_used=0,
                    owner_epoch=0,
                    state_revision=0,
                    can_restart=False,
                    restart_block_reason="not_failed",
                )
            )
            for module in MODULES
        }
        self._data = _Durable(version=2, restarts=[], resources=[], unconfirmed_cleanup=[])
        self.unavailable = False
        try:
            self._load()
        except (OSError, ValueError):
            if not tolerate_corruption:
                raise
            # Keep management alive while preserving the bad ledger for diagnosis.
            # This projection is a real storage failure, never a fresh retry budget.
            self.unavailable = True
            for module in MODULES:
                self._change(
                    module,
                    phase="cleanup_blocked",
                    retries_used=3,
                    reason="recovery ledger invalid",
                    restart_block_reason="ledger_unavailable",
                )
        self.begin_resource_tracking()

    def _load(self) -> None:
        path = self.path
        try:
            fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
        except FileNotFoundError:
            self._persist(self._data)
            return
        with os.fdopen(fd, "rb") as stream:
            info = os.fstat(stream.fileno())
            if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
                raise ValueError("unsafe recovery ledger")
            try:
                raw = stream.read(65537)
                if len(raw) > 65536:
                    raise ValueError("oversize ledger")
                loaded = _RECOVERY_RECORDS.validate_json(raw)
                # //Compatible: validate and convert before the atomic replacement.
                records = loaded.migrate() if isinstance(loaded, _LegacyDurable) else loaded
            except ValueError as exc:
                raise ValueError("invalid recovery ledger") from exc
        restarts = [
            row.model_copy(update={"status": "canceled"}) if row.status == "pending" else row
            for row in records.restarts
        ]
        # //Compatible: rewrite any valid v1 file even when it has no pending receipts.
        if isinstance(loaded, _LegacyDurable) or restarts != records.restarts:
            self._persist(records.model_copy(update={"restarts": restarts}))
        else:
            self._data = records

    def _budget(self, module: RecoveryModuleId) -> _Budget:
        return self._budgets[module]

    def state(self, module: RecoveryModuleId) -> ModuleRecoveryState:
        with self._lock:
            return self._budget(module).state.model_copy(deep=True)

    def snapshot(self) -> ModuleRecoverySnapshot:
        with self._lock:
            now = time.monotonic()
            for module in MODULES:
                self.refresh_resources(module, now=now)
            return ModuleRecoverySnapshot(
                service_run_id=self.run_id, modules=[self.state(m) for m in MODULES]
            )

    def _change(
        self,
        module: RecoveryModuleId,
        *,
        phase: RecoveryPhase,
        retries_used: int | None = None,
        owner_epoch: int | None = None,
        reason: str | None = None,
        last_error_at: float | None = None,
        failure_id: str | None = None,
        root_cause_module: RecoveryModuleId | None = None,
        can_restart: bool | None = None,
        restart_block_reason: RecoveryBlockReason | None = None,
    ) -> None:
        budget = self._budget(module)
        old = budget.state
        budget.state = ModuleRecoveryState(
            module_id=module,
            phase=phase,
            retries_used=old.retries_used if retries_used is None else retries_used,
            owner_epoch=old.owner_epoch if owner_epoch is None else owner_epoch,
            state_revision=old.state_revision + 1,
            failure_id=old.failure_id if failure_id is None else failure_id,
            root_cause_module=old.root_cause_module
            if root_cause_module is None
            else root_cause_module,
            last_error_at=old.last_error_at if last_error_at is None else last_error_at,
            reason=old.reason if reason is None else reason,
            can_restart=old.can_restart if can_restart is None else can_restart,
            restart_block_reason=restart_block_reason,
        )

    def _persist(self, records: _Durable) -> None:
        if self.unavailable:
            raise ValueError("recovery ledger unavailable")
        # The service holds its exclusive lifetime lock. Never follow a ledger symlink.
        if self.path.is_symlink():
            raise ValueError("unsafe recovery ledger symlink")
        temporary = self.path.with_name(f".{self.path.name}.{uuid.uuid4().hex}")
        fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
        try:
            with os.fdopen(fd, "wb") as stream:
                stream.write(records.model_dump_json().encode())
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
            directory = os.open(self.path.parent, os.O_RDONLY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            temporary.unlink(missing_ok=True)
        self._data = records

    def attempt(self, module: RecoveryModuleId, owner: str, *, now: float) -> AttemptPermit:
        with self._lock:
            self.refresh_resources(module, now=now)
            state = self.state(module)
            retry_after = max(0.0, self._retry_at.get(module, 0) - now)
            allowed = (
                module not in self._inflight
                and state.phase
                not in {
                    "exhausted",
                    "cleanup_blocked",
                    "failed",
                }
                and retry_after == 0
            )
            if allowed:
                budget = self._budget(module)
                used = state.retries_used + int(budget.retry_required)
                if used > 3:
                    self._change(
                        module, phase="exhausted", can_restart=True, restart_block_reason=None
                    )
                    allowed = False
                else:
                    self._owners[module] = owner
                    self._inflight.add(module)
                    self._started_at[module] = now
                    self._progress.pop(module, None)
                    self._change(
                        module,
                        phase="starting",
                        retries_used=used,
                        owner_epoch=state.owner_epoch + 1,
                        can_restart=False,
                        restart_block_reason="in_progress",
                    )
            state = self.state(module)
            return AttemptPermit(
                allowed=allowed,
                service_run_id=self.run_id,
                owner_epoch=state.owner_epoch,
                state_revision=state.state_revision,
                retry_after=retry_after,
            )

    def _require(self, module: RecoveryModuleId, owner: str) -> None:
        if self._owners.get(module) != owner or module not in self._inflight:
            raise ValueError("stale or foreign recovery provider")

    def failed(
        self,
        module: RecoveryModuleId,
        owner: str,
        reason: str,
        *,
        now: float,
        cleanup_proven: bool = True,
        permanent: bool = False,
        automatic: bool = True,
    ) -> None:
        with self._lock:
            self._require(module, owner)
            self._budget(module).retry_required = True
            self._inflight.discard(module)
            self._progress.pop(module, None)
            exhausted = self.state(module).retries_used == 3
            phase: RecoveryPhase
            block: RecoveryBlockReason | None
            if not cleanup_proven:
                self._budget(module).blocked_phase = (
                    "failed"
                    if permanent or not automatic
                    else "exhausted"
                    if exhausted
                    else "backoff"
                )
                phase, block, can_restart = "cleanup_blocked", "cleanup_unproven", False
            elif permanent:
                phase, block, can_restart = "failed", "permanent_failure", False
            elif not automatic:
                phase, block, can_restart = "failed", None, True
            elif exhausted:
                phase, block, can_restart = "exhausted", None, True
            else:
                phase, block, can_restart = "backoff", "in_progress", False
            self._change(
                module,
                phase=phase,
                reason=reason[:24],
                last_error_at=time.time(),
                failure_id=uuid.uuid4().hex,
                root_cause_module=module,
                can_restart=can_restart,
                restart_block_reason=block,
            )
            self._retry_at[module] = now + 2
            cleanup = self._data.unconfirmed_cleanup
            restarts = self._data.restarts
            if phase == "cleanup_blocked":
                if module not in cleanup:
                    cleanup = [*cleanup, module]
                restarts = self._finished_restarts(module, "cleanup_blocked")
            elif phase == "failed":
                restarts = self._finished_restarts(module, "canceled")
            elif phase == "exhausted":
                restarts = self._finished_restarts(module, "exhausted")
            if cleanup != self._data.unconfirmed_cleanup or restarts != self._data.restarts:
                self._persist(
                    self._data.model_copy(
                        update={"restarts": restarts, "unconfirmed_cleanup": cleanup}
                    )
                )

    def healthy(
        self,
        module: RecoveryModuleId,
        owner: str,
        *,
        now: float,
        reported_at: float,
        sequence: int,
        confirms_probe: bool = False,
    ) -> bool:
        """Account for this instance's report, independently of algorithm sample validity."""
        with self._lock:
            self._require(module, owner)
            if not math.isfinite(reported_at) or not 0 <= reported_at <= now:
                return False
            previous = self._progress.get(module)
            if previous and (sequence <= previous.sequence or reported_at <= previous.reported_at):
                return False
            online_since = (
                previous.online_since
                if previous is not None and (confirms_probe or now - previous.received_at < 1)
                else now
            )
            self._progress[module] = ServiceProgress(reported_at, now, sequence, online_since)
            if now - online_since < 5:
                return False
            return self._confirm_stable(module)

    def _confirm_stable(self, module: RecoveryModuleId) -> bool:
        if self.state(module).phase != "healthy":
            restarts = self._finished_restarts(module, "recovered")
            if restarts != self._data.restarts:
                self._persist(self._data.model_copy(update={"restarts": restarts}))
            self._budget(module).retry_required = False
            self._change(
                module,
                phase="healthy",
                retries_used=0,
                reason="",
                can_restart=False,
                restart_block_reason="not_failed",
            )
        return True

    def ready(self, module: RecoveryModuleId, owner: str, *, now: float) -> None:
        """Start supervision at a real ready/handshake event, including a lost first report."""
        with self._lock:
            self._require(module, owner)
            if module not in self._progress:
                self._progress[module] = ServiceProgress(float("-inf"), now, -1, now)

    def confirmed_response(self, module: RecoveryModuleId, owner: str, *, now: float) -> None:
        """A target service reply confirms online time without inventing a data sequence."""
        with self._lock:
            self._require(module, owner)
            previous = self._progress.get(module)
            if previous is None:
                self.ready(module, owner, now=now)
                return
            self._progress[module] = ServiceProgress(
                previous.reported_at, now, previous.sequence, previous.online_since
            )
            if now - previous.online_since >= 5:
                self._confirm_stable(module)

    def progress(self, module: RecoveryModuleId) -> ServiceProgress | None:
        with self._lock:
            return self._progress.get(module)

    def owner_active(self, module: RecoveryModuleId, owner: str, epoch: int) -> bool:
        with self._lock:
            return (
                self._owners.get(module) == owner
                and module in self._inflight
                and self.state(module).owner_epoch == epoch
            )

    def probe_required(self, module: RecoveryModuleId, owner: str, *, now: float) -> bool:
        """A silence hint, never proof of failure or permission to replace an owner."""
        with self._lock:
            self._require(module, owner)
            progress = self._progress.get(module)
            return progress is not None and now - progress.received_at >= 1

    def register_resource(
        self, module: RecoveryModuleId, pid: int, birth: int, uid: int, group: int
    ) -> None:
        with self._lock:
            resource = OwnedResource(
                module_id=module,
                pid=pid,
                birth=birth,
                uid=uid,
                group=group,
                service_run_id=self.run_id,
            )
            for previous in self._data.resources:
                if previous.pid == pid and previous.birth == birth and previous.module_id == module:
                    if previous.service_run_id != self.run_id:
                        raise ValueError("resource lease already belongs to another owner")
                    return
            resources = self._data.resources
            if len(resources) >= 120:
                resources = self._prune_resources()
            if len(resources) >= 128:
                raise ValueError("owned resource registry capacity reached")
            self._persist(self._data.model_copy(update={"resources": [*resources, resource]}))

    def begin_resource_tracking(self) -> None:
        """Project saved cleanup evidence into the new service's live state."""
        with self._lock:
            for module in self._data.unconfirmed_cleanup:
                if self._budget(module).state.phase == "idle":
                    self._change(
                        module,
                        phase="cleanup_blocked",
                        reason="prior cleanup unproven",
                        can_restart=False,
                        restart_block_reason="cleanup_unproven",
                    )

    def _prune_resources(self) -> list[OwnedResource]:
        from vehicle_core.owned_processes import group_active, identity

        keep = []
        for row in self._data.resources:
            if self._budget(row.module_id).state.phase == "cleanup_blocked":
                keep.append(row)
                continue
            try:
                current = identity(row.pid)
            except FileNotFoundError:
                current = None
            except (OSError, ValueError, IndexError):
                keep.append(row)
                continue
            if current is not None and current.birth == row.birth and not current.zombie:
                keep.append(row)
                continue
            covered = row.pid != row.group and any(
                root.pid == row.group
                and root.module_id == row.module_id
                and root.service_run_id == row.service_run_id
                for root in self._data.resources
            )
            if not covered and group_active(row.group):
                keep.append(row)
        return keep

    def scope_ready(self, modules: tuple[RecoveryModuleId, ...], *, now: float) -> bool:
        with self._lock:
            for module in modules:
                self.refresh_resources(module, now=now)
            # A prior cleanup gap may have no resource left to verify.
            if any(
                module in self._data.unconfirmed_cleanup
                and self._budget(module).blocked_phase is None
                for module in modules
            ):
                return False
            return not any(
                row.module_id in modules
                and (
                    row.service_run_id != self.run_id
                    or self._budget(row.module_id).state.phase == "cleanup_blocked"
                )
                for row in self._data.resources
            )

    def resources_for(self, modules: tuple[RecoveryModuleId, ...]) -> tuple[OwnedResource, ...]:
        with self._lock:
            return tuple(
                row.model_copy(deep=True)
                for row in self._data.resources
                if row.module_id in modules
            )

    def release_resource(self, module: RecoveryModuleId, pid: int, birth: int) -> None:
        with self._lock:
            self._release_resources(
                [
                    row
                    for row in self._data.resources
                    if row.module_id == module and row.pid == pid and row.birth == birth
                ]
            )

    def release_resources(self, module: RecoveryModuleId) -> None:
        with self._lock:
            rows = [row for row in self._data.resources if row.module_id == module]
            self._release_resources(rows)

    def _release_resources(self, rows: list[OwnedResource]) -> None:
        from vehicle_core.owned_processes import OwnedCleanupBlocked, group_active, identity

        for row in rows:
            try:
                current = identity(row.pid)
            except FileNotFoundError:
                current = None
            if current is not None and current.birth == row.birth and not current.zombie:
                raise OwnedCleanupBlocked("registered resource remains alive")
            if group_active(row.group):
                raise OwnedCleanupBlocked("registered process group remains alive")
        if rows:
            resources = [row for row in self._data.resources if row not in rows]
            self._persist(self._data.model_copy(update={"resources": resources}))

    def refresh_resources(self, module: RecoveryModuleId, *, now: float) -> None:
        with self._lock:
            from vehicle_core.owned_processes import group_active, identity

            budget = self._budget(module)
            old = [
                row
                for row in self._data.resources
                if row.module_id == module
                and (
                    row.service_run_id != self.run_id
                    or (
                        budget.state.phase == "cleanup_blocked" and budget.blocked_phase is not None
                    )
                )
            ]
            if not old:
                return
            if now - self._resource_checked.get(module, float("-inf")) < 1:
                return
            remaining = False
            for row in old:
                try:
                    current = identity(row.pid)
                except FileNotFoundError:
                    current = None
                except (OSError, ValueError, IndexError):
                    remaining = True
                    break
                if current is not None and current.birth == row.birth and not current.zombie:
                    remaining = True
                    break
                if group_active(row.group):
                    remaining = True
                    break
            if remaining:
                self._resource_checked[module] = now
                if budget.state.phase != "cleanup_blocked":
                    self._change(
                        module,
                        phase="cleanup_blocked",
                        reason="previous owner remains",
                        can_restart=False,
                        restart_block_reason="cleanup_unproven",
                    )
                return
            self._persist(
                self._data.model_copy(
                    update={
                        "resources": [row for row in self._data.resources if row not in old],
                        "unconfirmed_cleanup": self._without_unconfirmed_cleanup(module),
                    }
                )
            )
            self._resource_checked.pop(module, None)
            previous = budget.blocked_phase
            budget.blocked_phase = None
            if previous is not None:
                phase: RecoveryPhase = (
                    previous if previous in {"failed", "exhausted"} else "backoff"
                )
                self._change(
                    module,
                    phase=phase,
                    can_restart=phase == "exhausted",
                    reason="previous owner exited",
                    restart_block_reason=None if phase == "exhausted" else "in_progress",
                )
                self._retry_at[module] = now + 2
            elif budget.state.phase == "cleanup_blocked":
                self._change(
                    module,
                    phase="idle",
                    reason="",
                    restart_block_reason="not_failed",
                )

    def observed(
        self, module: RecoveryModuleId, *, now: float, reported_at: float, sequence: int
    ) -> None:
        with self._lock:
            owner = self._owners.get(module)
            if (
                owner is not None
                and module in self._inflight
                and reported_at >= self._started_at[module]
            ):
                self.healthy(module, owner, now=now, reported_at=reported_at, sequence=sequence)

    def idle(self, module: RecoveryModuleId, owner: str, reason: str = "waiting for video") -> None:
        with self._lock:
            self._require(module, owner)
            self._inflight.discard(module)
            self._progress.pop(module, None)
            self._change(
                module,
                phase="waiting",
                reason=reason[:24],
                can_restart=False,
                restart_block_reason="not_failed",
            )

    def provider_lost(self, module: RecoveryModuleId, *, cleanup_proven: bool) -> None:
        with self._lock:
            owner = self._owners.get(module)
            if owner is not None and module in self._inflight:
                if cleanup_proven:
                    self.idle(module, owner, "waiting for parent")
                else:
                    self.failed(
                        module, owner, "provider exited", now=time.monotonic(), cleanup_proven=False
                    )
            elif cleanup_proven:
                budget = self._budget(module)
                phase = budget.blocked_phase
                if budget.state.phase == "cleanup_blocked" and phase is not None:
                    if module in self._data.unconfirmed_cleanup:
                        cleanup = self._without_unconfirmed_cleanup(module)
                        self._persist(
                            self._data.model_copy(update={"unconfirmed_cleanup": cleanup})
                        )
                    budget.blocked_phase = None
                    self._change(
                        module,
                        phase=phase,
                        can_restart=phase == "exhausted",
                        reason="parent cleanup confirmed",
                        restart_block_reason=None if phase == "exhausted" else "in_progress",
                    )

    def waiting(self, module: RecoveryModuleId, reason: str) -> None:
        with self._lock:
            if module in self._inflight or self.state(module).phase in {
                "exhausted",
                "cleanup_blocked",
                "failed",
            }:
                return
            state = self.state(module)
            if state.phase == "waiting" and state.reason == reason[:24]:
                return
            self._change(module, phase="waiting", reason=reason[:24])

    def restart(self, body: ModuleRestartBody) -> ModuleRestartReceipt:
        with self._lock:
            for row in self._data.restarts:
                if row.body.restart_id == body.restart_id:
                    if row.body != body:
                        raise ValueError("restart id conflict")
                    return row.receipt.model_copy(deep=True)
            state = self.state(body.module_id)
            if (
                body.expected_service_run_id != self.run_id
                or body.expected_owner_epoch != state.owner_epoch
                or body.expected_state_revision != state.state_revision
            ):
                raise ValueError("stale recovery state")
            if not state.can_restart or any(
                r.status == "pending" and r.body.module_id == body.module_id
                for r in self._data.restarts
            ):
                raise ValueError("restart unavailable")
            if len(self._data.restarts) >= 32:
                raise ValueError("restart receipt capacity; operator intervention required")
            receipt = ModuleRestartReceipt(
                restart_id=body.restart_id,
                module_id=body.module_id,
                service_run_id=self.run_id,
                state_revision=state.state_revision + 1,
            )
            restart = _Restart(body=body, receipt=receipt)
            restarts = [*self._data.restarts, restart]
            self._persist(self._data.model_copy(update={"restarts": restarts}))
            # Manual restart spends a retry on its next attempt in this service run.
            self._budget(body.module_id).retry_required = True
            self._change(
                body.module_id,
                phase="waiting",
                retries_used=0,
                can_restart=False,
                restart_block_reason="in_progress",
            )
            return receipt

    def _without_unconfirmed_cleanup(self, module: RecoveryModuleId) -> list[RecoveryModuleId]:
        return [item for item in self._data.unconfirmed_cleanup if item != module]

    def _finished_restarts(self, module: RecoveryModuleId, status: RestartStatus) -> list[_Restart]:
        return [
            row.model_copy(update={"status": status})
            if row.body.module_id == module and row.status == "pending"
            else row
            for row in self._data.restarts
        ]

    def result(self, restart_id: str) -> ModuleRestartResult:
        with self._lock:
            row = next((r for r in self._data.restarts if r.body.restart_id == restart_id), None)
            if row is None:
                raise ValueError("unknown restart id")
            return ModuleRestartResult(
                receipt=row.receipt, status=row.status, state=self.state(row.body.module_id)
            )
