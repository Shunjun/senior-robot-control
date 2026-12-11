"""Map selection, lifecycle operations and coalesced checkpoint publication."""

from __future__ import annotations

import asyncio
import logging
import sqlite3
from contextlib import ExitStack
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Literal
from uuid import uuid4

from senior_contracts.errors import ErrorCode
from senior_contracts.mapping import (
    MapActivateRequest,
    MapCatalogData,
    MapClearRequest,
    MapCreateRequest,
    MapDeleteRequest,
    MapPhase,
    MapRefPayload,
    MapSelectionPayload,
)

from minimal_vehicle.database import Database
from minimal_vehicle.map_storage import Catalog, MapStorage, Receipt, graph_files
from minimal_vehicle.raster import CellDisplay, Raster, RasterReads, cell_raster
from minimal_vehicle.slam_io import (
    MappedObservation,
    SlamError,
    SlamIO,
    SlamSession,
    occupancy_raster,
)
from minimal_vehicle.stable_checkpoint import FixedCapture

LOGGER = logging.getLogger(__name__)
MapCommand = MapCreateRequest | MapActivateRequest | MapDeleteRequest | MapClearRequest
MapOperationStatus = Literal["running", "succeeded", "failed"]
MAP_COMMANDS = (MapCreateRequest, MapActivateRequest, MapDeleteRequest, MapClearRequest)
MAP_FAILURES = (OSError, sqlite3.Error, ValueError, RuntimeError)
FULL_SAVE_INTERVAL = 30.0


class Mapping:
    """Own the committed selection and admit one mutation or checkpoint at a time."""

    def __init__(self, storage: MapStorage, slam: SlamIO, catalog: Catalog) -> None:
        self._storage = storage
        self._slam = slam
        self._catalog = catalog
        self._lock = asyncio.Lock()
        self._changed = asyncio.Event()
        self._display_changed = asyncio.Event()
        self._display_task: asyncio.Task[None] | None = None
        self._preview_owner: tuple[SlamSession, str | None] | None = None
        self._reads: set[RasterReads] = set()
        self._pending: dict[str, tuple[str, asyncio.Task[ErrorCode | None]]] = {}
        self._failures: dict[str, tuple[str, ErrorCode]] = {}
        self._closing = False
        self._retired: SlamSession | None = None
        self._runtime_blocked = False
        self._phase: MapPhase = "idle" if catalog.active_id is None else "loading"
        self.raster: Raster | None = None
        self._saved_fixed: tuple[str, int, int] | None = None
        self._save_not_before = 0.0
        self._retry_delay = 1.0
        self._save_timer: asyncio.TimerHandle | None = None

    @classmethod
    async def open(
        cls,
        root: Path,
        slam: SlamIO,
        *,
        database: Database | None = None,
        robot_id: str | None = None,
    ) -> Mapping:
        storage = MapStorage(root, database=database, robot_id=robot_id)
        catalog = await asyncio.to_thread(storage.open)
        return cls(storage, slam, catalog)

    @property
    def ref(self) -> MapRefPayload | None:
        active = self._catalog.entries.get(self._catalog.active_id)
        return active.map_ref if active is not None else None

    @property
    def generation(self) -> str | None:
        if self._catalog.active_id is None:
            return None
        return f"{self._catalog.active_id}:{self._catalog.generation}"

    @property
    def observation(self) -> MappedObservation | None:
        """Only the selected backend may overlay a committed grid."""
        session = self._slam.active
        if self.raster is None or session is None or not session.alive:
            return None
        return session.observation

    def catalog(self, robot_id: str) -> MapCatalogData:
        ref = self.ref
        state = "none" if ref is None else ("ready" if self.raster is not None else "matching")
        return MapCatalogData(
            robot_id=robot_id,
            entries=list(self._catalog.entries.values()),
            selection=MapSelectionPayload(
                map_ref=ref, generation=self._catalog.generation, state=state
            ),
            runtime_available=True,
            phase=self._phase,
        )

    def open_reads(self, epoch: int) -> RasterReads:
        reads = RasterReads(epoch)
        reads.select(self.generation)
        self._reads.add(reads)
        return reads

    def close_reads(self, reads: RasterReads) -> None:
        reads.clear()
        self._reads.discard(reads)

    async def run(self) -> None:
        """Restore the selected graph, then process only the latest SDK sample."""
        self._display_task = asyncio.create_task(self._refresh_display())
        async with self._lock:
            active = self._catalog.entries.get(self._catalog.active_id)
            if active is not None:
                try:
                    session, raster = await self._start(
                        active.map_ref.map_id, active.checkpoint_id is not None
                    )
                    self._select(self._catalog, session, raster)
                except MAP_FAILURES:
                    LOGGER.exception("Could not restore the selected map")
                    self._phase = "failed"
        while not self._closing:
            await self._changed.wait()
            self._changed.clear()
            async with self._lock:
                if not self._closing:
                    await self._save_latest()

    async def close(self) -> None:
        """Finish admitted transactions before releasing the SLAM process."""
        self._closing = True
        self._cancel_save_timer()
        self._changed.set()
        self._display_changed.set()
        if self._display_task is not None:
            await self._display_task
        await asyncio.gather(*(task for _, task in self._pending.values()), return_exceptions=True)
        async with self._lock:
            if self._retired is not None:
                await self._retired.close()
                self._retired = None
            await self._slam.close()

    async def _start(self, map_id: str, restoring: bool) -> tuple[SlamSession, Raster | None]:
        if not restoring:
            return await self._slam.start(None, self._changed.set), None
        with TemporaryDirectory(prefix="minimal-vehicle-restore-") as temp:
            prefix = Path(temp) / "map"
            stage = self._stage_native_restore if self._slam.native else self._storage.extract_graph
            await asyncio.to_thread(stage, map_id, prefix)
            session = await self._slam.start(prefix, self._changed.set)
            try:
                if session.restored_fixed is not None:
                    return session, session.restored_fixed.raster
                if session.latest is None:
                    raise SlamError("SLAM did not render the restored graph")
                raster = await asyncio.to_thread(occupancy_raster, session.latest)
            except BaseException:
                await session.close()
                raise
        return session, raster

    def _stage_native_restore(self, map_id: str, prefix: Path) -> None:
        saved = self._storage.read_checkpoint(map_id)
        posegraph, data = graph_files(prefix)
        posegraph.write_bytes(saved.posegraph)
        data.write_bytes(saved.scan_data)
        if saved.fixed is not None:
            saved.fixed.stage_restore(prefix)

    def _select(self, catalog: Catalog, session: SlamSession | None, raster: Raster | None) -> None:
        previous = self._slam.active
        if previous is not None:
            previous.display_changed = None
        self._preview_owner = None
        self._catalog = catalog
        self._slam.active = session
        if session is not None:
            session.display_changed = self._display_changed.set
        self._display_changed.set()
        self.raster = raster
        restored = session.restored_fixed if session is not None else None
        self._saved_fixed = restored.fixed.identity if restored is not None else None
        self._cancel_save_timer()
        self._retry_delay = 1.0
        self._save_not_before = (
            asyncio.get_running_loop().time() + FULL_SAVE_INTERVAL
            if restored is not None and session.cell_owner is True
            else 0.0
        )
        if session is not None and session.cell_owner is True:
            self._changed.set()
        for reads in self._reads:
            reads.select(self.generation)
        self._phase = "idle" if session is None else "mapping"

    async def _refresh_display(self) -> None:
        """Coalesce display samples independently of the durable transaction lock."""
        while not self._closing:
            await self._display_changed.wait()
            self._display_changed.clear()
            session = self._slam.active
            generation = self.generation
            if self._closing or session is None or not session.alive:
                continue
            grid = session.stable_grid
            if grid is None:
                continue
            try:
                convert = cell_raster if isinstance(grid, CellDisplay) else occupancy_raster
                raster = await asyncio.to_thread(convert, grid, self.raster)
            except MAP_FAILURES:
                LOGGER.exception("Could not convert the stable display map")
                continue
            if (
                not self._closing
                and self._slam.active is session
                and session.alive
                and self.generation == generation
                and session.stable_grid is grid
            ):
                self.raster = raster
                self._preview_owner = (session, generation)

    def _cancel_save_timer(self) -> None:
        if self._save_timer is not None:
            self._save_timer.cancel()
            self._save_timer = None

    def _wake_at_save_deadline(self) -> None:
        def wake() -> None:
            self._save_timer = None
            self._changed.set()

        if self._save_timer is None and not self._closing:
            self._save_timer = asyncio.get_running_loop().call_at(self._save_not_before, wake)

    async def _save_latest(self) -> None:
        session = self._slam.active
        if session is None:
            return
        if not session.alive:
            self._cancel_save_timer()
            self._phase = "failed"
            return
        cell_owner = session.cell_owner is True
        loop = asyncio.get_running_loop()
        try:
            hint = session.fixed_hint
            saved = self._saved_fixed
            sample = self.raster
            if hint is None:
                if session.cell_owner is not False:
                    return
                if saved is not None or session.latest is None:
                    return
                sample = await asyncio.to_thread(occupancy_raster, session.latest, self.raster)
                if sample is self.raster:
                    return
            elif saved is not None and hint[0] == saved[0] and hint[1:] <= saved[1:]:
                return
            if cell_owner:
                if loop.time() < self._save_not_before:
                    self._wake_at_save_deadline()
                    return
                self._cancel_save_timer()
                if session.pending_serialization is not None:
                    return  # Its terminal response or the owner's exit wakes the writer.
            self._phase = "saving"
            map_id = self._catalog.active_id
            if map_id is None:
                raise SlamError("missing active checkpoint selection")
            with ExitStack() as files:
                prefix = (
                    Path(files.enter_context(TemporaryDirectory(prefix="minimal-vehicle-save-")))
                    / "map"
                )
                try:
                    frozen = await session.checkpoint(prefix)
                finally:
                    if cell_owner and session.pending_serialization is not None:
                        # A service timeout or cancelled caller cannot stop the
                        # SDK writing. Keep this unique prefix until the RPC settles.
                        cleanup = files.pop_all()
                        session.pending_serialization.add_done_callback(lambda _: cleanup.close())
                if isinstance(frozen, FixedCapture):
                    raster = frozen.raster
                    if self.raster is not None and raster.grid_id == self.raster.grid_id:
                        raster = self.raster
                    entry = self._catalog.entries[map_id]
                    self._catalog = await asyncio.to_thread(
                        self._storage.save_fixed,
                        map_id,
                        raster,
                        prefix,
                        frozen.fixed,
                        expected_checkpoint_id=entry.checkpoint_id,
                        expected_generation=self._catalog.generation,
                    )
                    self._saved_fixed = frozen.fixed.identity
                    if cell_owner:
                        self._save_not_before = loop.time() + FULL_SAVE_INTERVAL
                        self._retry_delay = 1.0
                else:
                    if hint is not None or saved is not None:
                        raise SlamError("fixed map checkpoint did not produce its native cut")
                    raster = await asyncio.to_thread(occupancy_raster, frozen, sample)
                    self._catalog = await asyncio.to_thread(
                        self._storage.save,
                        map_id,
                        raster,
                        prefix,
                        expected_generation=self._catalog.generation,
                    )
            # A frozen checkpoint owns its own pixels; it cannot roll back live display.
            if self._preview_owner != (session, self.generation):
                self.raster = raster
            self._phase = "mapping"
        except MAP_FAILURES:
            LOGGER.exception("Could not save the active map")
            self._phase = "failed"
            if cell_owner and session.alive:
                self._save_not_before = loop.time() + self._retry_delay
                self._retry_delay = min(2 * self._retry_delay, FULL_SAVE_INTERVAL)
                self._wake_at_save_deadline()

    async def command(self, request: MapCommand) -> ErrorCode | None:
        operation_id = request.payload.operation_id
        fingerprint = sha256(
            f"{request.type}:{request.payload.model_dump_json()}".encode()
        ).hexdigest()
        failure = self._failures.get(operation_id)
        if failure is not None:
            return failure[1] if failure[0] == fingerprint else ErrorCode.CONFLICT
        pending = self._pending.get(operation_id)
        if pending is not None:
            return (
                await asyncio.shield(pending[1])
                if pending[0] == fingerprint
                else ErrorCode.CONFLICT
            )
        if self._closing:
            return ErrorCode.UNAVAILABLE
        task = asyncio.create_task(self._admitted(request, fingerprint))
        self._pending[operation_id] = (fingerprint, task)
        return await asyncio.shield(task)

    async def _admitted(self, request: MapCommand, fingerprint: str) -> ErrorCode | None:
        operation_id = request.payload.operation_id
        try:
            async with self._lock:
                try:
                    receipt = await asyncio.to_thread(self._storage.receipt, operation_id)
                    if receipt is not None:
                        return (
                            receipt.error if receipt.command == fingerprint else ErrorCode.CONFLICT
                        )
                    error = await self._change(request, fingerprint)
                except MAP_FAILURES:
                    LOGGER.exception("Could not complete map operation %s", request.type)
                    error = ErrorCode.UNAVAILABLE
                if error is not None:
                    target = (
                        None
                        if isinstance(request, MapCreateRequest)
                        else request.payload.body.map_id
                    )
                    await self._record_failure(
                        operation_id,
                        fingerprint,
                        error,
                        target if target in self._catalog.entries else None,
                    )
                return error
        finally:
            self._pending.pop(operation_id, None)

    async def _record_failure(
        self, operation_id: str, fingerprint: str, error: ErrorCode, map_id: str | None = None
    ) -> None:
        receipt = Receipt(operation_id, fingerprint, self._catalog.generation, error, map_id)
        try:
            existing = await asyncio.to_thread(self._storage.receipt, operation_id)
            if existing is not None:
                return
            await asyncio.to_thread(self._storage.record_failure, receipt)
        except sqlite3.Error:
            LOGGER.exception("Could not persist the map failure receipt")
            self._failures[operation_id] = (fingerprint, error)

    async def _change(self, request: MapCommand, fingerprint: str) -> ErrorCode | None:
        payload = request.payload
        body = payload.body
        current = self._catalog
        if self._retired is not None or self._runtime_blocked:
            return ErrorCode.UNAVAILABLE
        # //Compatible: MapClearBody is OpenBody; require its retained selection fence
        # locally without changing the older shared contract or dispatchers.
        expected = getattr(body, "expected_generation", None)
        if type(expected) is not int or expected != current.generation:
            return ErrorCode.CONFLICT
        if isinstance(request, MapClearRequest):
            return await self._clear(request, fingerprint)
        previous = self._slam.active
        active_id = current.active_id
        create = delete = None
        selecting = False
        if isinstance(request, MapCreateRequest):
            if len(current.entries) >= 64:
                return ErrorCode.CONFLICT
            active_id = uuid4().hex
            create = (active_id, request.payload.body.name.strip())
            selecting = True
        else:
            target = request.payload.body
            entry = current.entries.get(target.map_id)
            if entry is None or entry.map_ref.reference_revision != target.reference_revision:
                return ErrorCode.CONFLICT
            if isinstance(request, MapDeleteRequest):
                delete = target.map_id
                if delete == active_id:
                    active_id = None
                    selecting = True
            else:
                active_id = target.map_id
                selecting = active_id != current.active_id or previous is None or not previous.alive

        generation = current.generation + int(selecting)
        receipt = Receipt(payload.operation_id, fingerprint, generation)
        candidate, raster = None, None
        if selecting:
            self._phase = "loading"
        try:
            if selecting and active_id is not None:
                entry = current.entries.get(active_id)
                candidate, raster = await self._start(
                    active_id, entry is not None and entry.checkpoint_id is not None
                )
            catalog = await asyncio.to_thread(
                self._storage.change, active_id, receipt, create=create, delete=delete
            )
        except BaseException:
            if candidate is not None:
                await candidate.close()
            if selecting:
                self._phase = "failed"
            raise
        if selecting:
            self._select(catalog, candidate, raster)
            if previous is not None:
                try:
                    await previous.close()
                except MAP_FAILURES:
                    LOGGER.exception(
                        "Could not release the previous SLAM session after committing selection"
                    )
        else:
            self._catalog = catalog
        return None

    async def _clear(self, request: MapClearRequest, fingerprint: str) -> ErrorCode | None:
        body = request.payload.body
        current = self._catalog
        entry = current.entries.get(body.map_id)
        if (
            body.map_id != current.active_id
            or entry is None
            or entry.map_ref.reference_revision != body.reference_revision
        ):
            return ErrorCode.CONFLICT
        # Commit the destructive boundary before any process work. A crash or
        # failed start must never leave a durable success or restore the old cut.
        receipt = Receipt(
            request.payload.operation_id,
            fingerprint,
            current.generation + 1,
            ErrorCode.UNAVAILABLE,
            body.map_id,
        )
        catalog = await asyncio.to_thread(
            self._storage.clear, body.map_id, receipt, expected_generation=current.generation
        )
        self._retired = self._slam.active
        self._select(catalog, None, None)
        self._phase = "loading"
        try:
            if self._retired is not None:
                await self._retired.close()
                self._retired = None
            # start() owns cleanup of its candidate. If cleanup itself fails,
            # no candidate handle is returned; fence all later starts as well.
            self._runtime_blocked = True
            candidate, raster = await self._start(body.map_id, False)
            self._runtime_blocked = False
            self._select(catalog, candidate, raster)
            await asyncio.to_thread(self._storage.complete_clear, receipt)
        except BaseException:
            # A failed close is quarantined: no further operation may start a
            # second owner. A late callback only wakes an empty/new selection.
            self._phase = "failed"
            raise
        return None

    async def query(self, operation_id: str) -> tuple[MapOperationStatus, ErrorCode | None]:
        """Return the status of the actual pending or recorded map operation."""
        failure = self._failures.get(operation_id)
        if failure is not None:
            return "failed", failure[1]
        if operation_id in self._pending:
            return "running", None
        try:
            receipt = await asyncio.to_thread(self._storage.receipt, operation_id)
        except sqlite3.Error:
            return "failed", ErrorCode.UNAVAILABLE
        if receipt is None:
            return "failed", ErrorCode.OPERATION_UNKNOWN
        if receipt.error is not None:
            return "failed", receipt.error
        return "succeeded", None
