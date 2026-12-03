"""One serial mapping lifecycle. Loading is a barrier, never a second live session."""

import asyncio
import logging
import os
from typing import Literal, Protocol, overload, runtime_checkable

from senior_contracts.wire import (
    MapCalibrationBody,
    MapCreateBody,
    MapHomeBody,
    MapPhase,
    MapTargetBody,
)

from senior_mapping.catalog import CatalogEntry, MapCatalog, MapSelection
from senior_mapping.catalog_api import MapCommand
from senior_mapping.workspace import WorkspaceGrid
from vehicle_core.errors import DomainError, ErrorCode
from vehicle_core.ipc import IpcError
from vehicle_core.owned_processes import OwnedCleanupBlocked
from vehicle_core.recovery_transport import SERVICE_RUN, ProviderReply, RecoveryProviderClient
from vehicle_core.values import Pose2D


@runtime_checkable
class FaultClosingSession(Protocol):
    async def close_failed(self) -> None: ...


class MappingSession(Protocol):
    entry: CatalogEntry
    localized: bool

    async def activate(self) -> None: ...
    async def flush(self) -> None: ...
    async def close(self) -> None: ...
    async def ingest(self, observation: object) -> None: ...
    async def edit_home(self, pose: Pose2D, expected_revision: int) -> None: ...
    def grid(self) -> WorkspaceGrid | None: ...


class MappingBackend(Protocol):
    async def stopped(self) -> bool: ...
    async def delete(self, entry: CatalogEntry) -> None: ...
    async def open(
        self, entry: CatalogEntry, *, restore: bool, seed: Pose2D | None = None
    ) -> MappingSession: ...


class MappingRuntime:
    def __init__(
        self, catalog: MapCatalog, backend: MappingBackend, *, restore_required: bool = False
    ) -> None:
        self.catalog, self.backend = catalog, backend
        self.phase: MapPhase = "idle"
        self._session: MappingSession | None = None
        self._lifecycle = asyncio.Lock()
        self._updates = asyncio.Lock()
        self._closing = False
        self._owns_reference = restore_required
        self.last_error: Exception | None = None
        self._recovery = (
            RecoveryProviderClient("mapping_runtime") if os.environ.get(SERVICE_RUN) else None
        )
        self._restore_selection: MapSelection | None = None
        self._restore_permitted = False
        self._restore_task: asyncio.Task[bool] | None = None
        self._selection_intent = 0
        self._health_timeout_logged_at = float("-inf")
        self._health_delivery: asyncio.Task[ProviderReply] | None = None
        self._reported_at = float("-inf")
        self._report_sequence = 0
        self._probe_token = 0

    @property
    def owns_reference(self) -> bool:
        return self._owns_reference

    def grid(self) -> WorkspaceGrid | None:
        return (
            self._session.grid()
            if self.phase in {"mapping", "saving", "pending_calibration"} and self._session
            else None
        )

    @property
    def map_generation(self) -> str | None:
        return getattr(self._session, "map_generation", None) if self.phase == "mapping" else None

    def report_progress(self, now: float) -> None:
        """Called by the actual catalog loop, including idle; never a timer thread."""
        recovery = self._recovery
        if recovery is None or self._closing or self.phase == "loading":
            return
        pending = self._health_delivery
        if pending is not None:
            if not pending.done():
                return
            self._health_delivery = None
            try:
                pending.result()
            except IpcError as exc:
                # //Compatible: Python 3.10 distinguishes asyncio.TimeoutError.
                if not isinstance(exc.__cause__, (TimeoutError, asyncio.TimeoutError)):
                    raise
                if now - self._health_timeout_logged_at >= 5:
                    logging.getLogger(__name__).warning("mapping health delivery timeout")
                    self._health_timeout_logged_at = now
        if not self._restore_permitted and self.phase != "idle":
            return
        if now - self._reported_at < 0.2:
            return
        self._report_sequence += 1
        self._health_delivery = asyncio.create_task(
            recovery.request(
                "health" if self._restore_permitted else "waiting",
                reported_at=now,
                sequence=self._report_sequence,
                probe_token=self._probe_token,
                reason="idle" if self.phase == "idle" else "",
            )
        )
        self._reported_at = now
        self._probe_token = 0

    async def _revoke_probe(self) -> None:
        self._probe_token = 0
        report, self._health_delivery = self._health_delivery, None
        if report is not None:
            report.cancel()
            await asyncio.gather(report, return_exceptions=True)

    async def watch_probe(self) -> tuple[int, int, int] | None:
        """Deliver a token only; the next normal catalog iteration must answer it."""
        recovery = self._recovery
        if recovery is None:
            await asyncio.Future[None]()
            return None
        while not self._closing:
            if not self._restore_permitted or self.phase == "loading":
                await asyncio.sleep(0.2)
                continue
            epoch = recovery.epoch
            intent = self._selection_intent
            sequence = self._report_sequence
            try:
                reply = await recovery.request("probe.wait")
            except IpcError:
                await asyncio.sleep(0.05)
                continue
            if not self.probe_current((epoch, intent, self._report_sequence)):
                continue
            if reply.probe_failed:
                failure = (epoch, intent, sequence)
                if self.probe_current(failure):
                    return failure
            elif reply.probe_token:
                self._probe_token = reply.probe_token
            if reply.probe_token or not reply.ok or reply.probe_failed:
                await asyncio.sleep(0.05)
        return None

    def probe_current(self, failure: tuple[int, int, int]) -> bool:
        recovery = self._recovery
        return (
            recovery is not None
            and not self._closing
            and self._restore_permitted
            and self.phase != "loading"
            and failure == (recovery.epoch, self._selection_intent, self._report_sequence)
        )

    async def ingest(self, observation: object) -> bool:
        # Do not queue loading-window data behind the switch barrier.
        if self.phase != "mapping" or self._closing:
            return False
        async with self._updates:
            if self.phase != "mapping" or self._session is None:
                return False
            error = getattr(self._session, "error", None)
            if error is not None:
                self.phase = "failed"
                self.last_error = error
                raise DomainError(ErrorCode.UNAVAILABLE, "automatic checkpoint failed") from error
            await self._session.ingest(observation)
            return True

    @overload
    async def execute(
        self, kind: Literal["map.create"], operation_id: str, body: MapCreateBody
    ) -> None: ...
    @overload
    async def execute(
        self, kind: Literal["map.activate", "map.delete"], operation_id: str, body: MapTargetBody
    ) -> None: ...
    @overload
    async def execute(
        self, kind: Literal["map.home"], operation_id: str, body: MapHomeBody
    ) -> None: ...
    @overload
    async def execute(
        self, kind: Literal["map.calibrate"], operation_id: str, body: MapCalibrationBody
    ) -> None: ...

    async def execute(
        self, kind: MapCommand, operation_id: str, body: MapCreateBody | MapTargetBody
    ) -> None:
        current = await self.catalog.selection()
        if current.generation != body.expected_generation:
            raise DomainError(ErrorCode.CONFLICT, "map selection changed")
        changes_owner = kind in {"map.create", "map.activate", "map.calibrate"} or (
            kind == "map.delete"
            and isinstance(body, MapTargetBody)
            and current.map_ref is not None
            and body.map_id == current.map_ref.map_id
        )
        if changes_owner:
            self._selection_intent += 1
            self._probe_token = 0
            self._restore_selection = None
            restoring = self._restore_task
            if restoring is not None and not restoring.done():
                restoring.cancel()
                await asyncio.gather(restoring, return_exceptions=True)
        async with self._lifecycle:
            if self._closing:
                raise DomainError(ErrorCode.UNAVAILABLE, "mapping is closing")
            selected = await self.catalog.selection()
            if selected.generation != body.expected_generation:
                raise DomainError(ErrorCode.CONFLICT, "map selection changed")
            target_body: MapTargetBody | None = None
            if kind == "map.create":
                if not isinstance(body, MapCreateBody):
                    raise DomainError(ErrorCode.VALIDATION, "map command body mismatch")
            elif isinstance(body, MapTargetBody):
                target_body = body
            else:
                raise DomainError(ErrorCode.VALIDATION, "map command body mismatch")
            target = (
                None
                if target_body is None
                else next(
                    (
                        row
                        for row in await self.catalog.list()
                        if row.map_ref.map_id == target_body.map_id
                        and row.map_ref.reference_revision == target_body.reference_revision
                    ),
                    None,
                )
            )
            if kind != "map.create" and target is None:
                raise DomainError(ErrorCode.CONFLICT, "map no longer exists")
            if kind == "map.home":
                if (
                    self.phase != "mapping"
                    or target is None
                    or target.map_ref != selected.map_ref
                    or self._session is None
                ):
                    raise DomainError(
                        ErrorCode.CONFLICT, "Home editing needs the active localized map"
                    )
                if not isinstance(body, MapHomeBody):
                    raise DomainError(ErrorCode.VALIDATION, "map command body mismatch")
                edit = body
                async with self._updates:
                    await self._session.edit_home(
                        Pose2D(edit.x, edit.y, edit.yaw), edit.expected_home_revision
                    )
                return
            if kind == "map.calibrate" and (
                target is None
                or target.map_ref != selected.map_ref
                or self.phase not in {"mapping", "pending_calibration"}
            ):
                raise DomainError(ErrorCode.CONFLICT, "calibration needs the selected map")
            if (
                kind in {"map.activate", "map.calibrate"}
                and target is not None
                and target.checkpoint_id is None
            ):
                raise DomainError(ErrorCode.CONFLICT, "target map has no complete checkpoint")
            if kind == "map.delete" and target is not None and target.map_ref != selected.map_ref:
                await self.catalog.delete_inactive(target.map_ref)
                await self.backend.delete(target)
                return
            if not await self.backend.stopped():
                raise DomainError(ErrorCode.CONFLICT, "stop the vehicle before changing maps")
            self._owns_reference = True
            self.phase = "loading"
            try:
                # Finish accepted updates and the old save before touching another graph.
                async with self._updates:
                    await self._retire()
                    if kind == "map.delete":
                        await self.catalog.withdraw(expected_generation=selected.generation)
                        assert target is not None
                        await self.catalog.delete_inactive(target.map_ref)
                        await self.backend.delete(target)
                        self.phase = "idle"
                        return
                    if self._recovery is not None:
                        permission = await self._recovery.request("attempt")
                        if (
                            not permission.ok
                            or permission.permit is None
                            or not permission.permit.allowed
                        ):
                            raise DomainError(ErrorCode.UNAVAILABLE, "mapping recovery is stopped")
                        self._restore_permitted = True
                    if kind == "map.create":
                        assert isinstance(body, MapCreateBody)
                        target = await self.catalog.create(operation_id, body.name)
                    assert target is not None
                    if kind != "map.create":
                        # Retiring the selected map may publish a newer complete checkpoint.
                        target = next(
                            row
                            for row in await self.catalog.list()
                            if row.map_ref == target.map_ref
                        )
                    if kind == "map.calibrate":
                        if not isinstance(body, MapCalibrationBody):
                            raise DomainError(ErrorCode.VALIDATION, "map command body mismatch")
                        hint = body
                        session = await self.backend.open(
                            target, restore=True, seed=Pose2D(hint.x, hint.y, hint.yaw)
                        )
                    else:
                        session = await self.backend.open(target, restore=kind != "map.create")
                    self._session = session
                    # New sessions publish their first complete graph/Home cut before selection.
                    target = session.entry
                    activation = await self.catalog.begin_activation(
                        target.map_ref, expected_generation=selected.generation
                    )
                    assert activation.token is not None
                    await self.catalog.finish_activation(
                        activation.token, localized=session.localized
                    )
                    await session.activate()
                    self._restore_selection = await self.catalog.selection()
                    self.phase = "mapping" if session.localized else "pending_calibration"
                    self.last_error = None
                    if self._recovery is not None and self._restore_permitted:
                        self._recovery.submit("ready")
            except BaseException as exc:
                self.phase = "failed"
                if isinstance(exc, Exception):
                    self.last_error = exc
                if self._recovery is not None and self._restore_permitted:
                    await self._close_faulted()
                    transient = isinstance(exc, (OSError, ConnectionError)) or (
                        isinstance(exc, DomainError)
                        and exc.code in {ErrorCode.UNAVAILABLE, ErrorCode.LOCALIZATION_UNAVAILABLE}
                    )
                    # A create/open without a selected complete checkpoint cannot be replayed.
                    await self._recovery.request(
                        "failed",
                        reason=(
                            "no complete checkpoint"
                            if kind == "map.create"
                            and target is not None
                            and target.checkpoint_id is None
                            else "explicit map attempt failed"
                        ),
                        cleanup_proven=True,
                        permanent=not transient,
                        automatic_replay=False,
                    )
                    self._restore_permitted = False
                raise

    async def restore(self) -> None:
        selected = await self.catalog.selection()
        self._restore_selection = selected if selected.map_ref is not None else None
        if selected.map_ref is not None:
            await self.recover_saved()

    @property
    def recovery_pending(self) -> bool:
        return self._restore_selection is not None and self.phase in {"idle", "loading", "failed"}

    async def recover_saved(self) -> bool:
        if self._restore_task is not None and not self._restore_task.done():
            return False
        intent = self._selection_intent
        task = asyncio.create_task(self._restore_once())
        self._restore_task = task
        try:
            return await task
        except asyncio.CancelledError:
            if intent != self._selection_intent and not self._closing:
                return False
            raise
        finally:
            if self._restore_task is task:
                self._restore_task = None

    async def _restore_once(self) -> bool:
        selected = self._restore_selection
        if selected is None or selected.map_ref is None or self._closing:
            return False
        async with self._lifecycle:
            if self._closing or await self.catalog.selection() != selected:
                self._restore_selection = None
                return False
            target = next(
                (row for row in await self.catalog.list() if row.map_ref == selected.map_ref), None
            )
            if target is None or target.checkpoint_id is None:
                self._restore_selection = None
                raise DomainError(ErrorCode.CONFLICT, "no complete checkpoint for recovery")
            if not await self.backend.stopped():
                if self._recovery is not None:
                    await self._recovery.request("waiting", reason="waiting for stop")
                return False
            # A faulted session is closed without pretending flush succeeded. Normal
            # external map switching continues to use _retire(), including its flush.
            async with self._updates:
                if self._session is not None:
                    await self._close_faulted()
                    self._session = None
                if self._recovery is not None:
                    permission = await self._recovery.request("attempt")
                    if (
                        not permission.ok
                        or permission.permit is None
                        or not permission.permit.allowed
                    ):
                        return False
                    self._restore_permitted = True
                self.phase = "loading"
                try:
                    session = await self.backend.open(target, restore=True)
                    self._session = session
                    if self._closing or await self.catalog.selection() != selected:
                        await self._close_faulted()
                        self._restore_selection = None
                        return False
                    self._session = session
                    # Renew the existing catalog/source publication barrier for the
                    # new backend boot. This is internal CAS, never external command replay.
                    activation = await self.catalog.begin_activation(
                        session.entry.map_ref, expected_generation=selected.generation
                    )
                    if activation.token is None:
                        raise DomainError(ErrorCode.CONFLICT, "missing restore activation token")
                    await self.catalog.finish_activation(
                        activation.token, localized=session.localized
                    )
                    self._restore_selection = await self.catalog.selection()
                    await session.activate()
                    self.phase = "mapping" if session.localized else "pending_calibration"
                    self.last_error = None
                    return True
                except BaseException as exc:
                    self.phase = "failed"
                    if isinstance(exc, Exception):
                        self.last_error = exc
                    if self._session is not None:
                        await self._close_faulted()
                        self._session = None
                    if isinstance(exc, asyncio.CancelledError):
                        if self._recovery is not None and self._restore_permitted:
                            await self._recovery.request("retire", reason="selection canceled")
                            self._restore_permitted = False
                        raise
                    transient = isinstance(exc, (OSError, ConnectionError)) or (
                        isinstance(exc, DomainError)
                        and exc.code in {ErrorCode.UNAVAILABLE, ErrorCode.LOCALIZATION_UNAVAILABLE}
                    )
                    if self._recovery is not None and self._restore_permitted:
                        await self._recovery.request(
                            "failed",
                            reason="saved restore failed",
                            cleanup_proven=not isinstance(exc, OwnedCleanupBlocked),
                            permanent=not transient,
                        )
                        self._restore_permitted = False
                    if not transient:
                        self._restore_selection = None
                    raise

    async def _close_faulted(self) -> None:
        session = self._session
        if session is None:
            return
        try:
            if isinstance(session, FaultClosingSession):
                await session.close_failed()
            else:
                # //Compatible: external adapters retain their explicit close barrier.
                await session.close()
        except (OSError, RuntimeError, DomainError):
            if self._recovery is not None and self._restore_permitted:
                await self._recovery.request(
                    "failed", reason="cleanup unproven", cleanup_proven=False
                )
                self._restore_permitted = False
            raise
        self._session = None

    async def failed_session(
        self, error: Exception, *, probe: tuple[int, int, int] | None = None
    ) -> None:
        async with self._lifecycle:
            async with self._updates:
                if probe is not None and not self.probe_current(probe):
                    return
                await self._revoke_probe()
                self.phase = "failed"
                self.last_error = error
                if self._session is not None:
                    await self._close_faulted()
                    self._session = None
                transient = isinstance(error, (OSError, ConnectionError)) or (
                    isinstance(error, DomainError)
                    and error.code in {ErrorCode.UNAVAILABLE, ErrorCode.LOCALIZATION_UNAVAILABLE}
                )
                if not transient:
                    self._restore_selection = None
                if self._recovery is not None and self._restore_permitted:
                    await self._recovery.request(
                        "failed",
                        reason="mapping input failed",
                        cleanup_proven=True,
                        permanent=not transient,
                    )
                    self._restore_permitted = False

    async def _retire(self) -> None:
        await self._revoke_probe()
        if self._session is not None:
            await self._session.flush()
            await self._session.close()
            self._session = None
        if self._recovery is not None and self._restore_permitted:
            await self._recovery.request("retire", reason="map selection changed")
            self._restore_permitted = False

    async def close(self) -> None:
        self._closing = True
        await self._revoke_probe()
        self._restore_selection = None
        restoring = self._restore_task
        if restoring is not None and not restoring.done():
            restoring.cancel()
            await asyncio.gather(restoring, return_exceptions=True)
        if self._recovery is not None:
            self._recovery.close()
        async with self._lifecycle:
            self.phase = "loading"
            async with self._updates:
                try:
                    if self._session is not None:
                        try:
                            await self._session.flush()
                        finally:
                            await self._session.close()
                            self._session = None
                finally:
                    self.phase = "idle"
