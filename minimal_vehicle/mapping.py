"""Map selection, lifecycle operations and coalesced checkpoint publication."""

from __future__ import annotations

import asyncio
import logging
import sqlite3
from contextlib import ExitStack
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Literal
from uuid import uuid4

from senior_contracts.errors import ErrorCode
from senior_contracts.mapping import (
    MapActivateRequest,
    MapCalibrateRequest,
    MapCatalogData,
    MapClearRequest,
    MapCreateRequest,
    MapDeleteRequest,
    MapHomeRequest,
    MapPhase,
    MapRefPayload,
    MapSelectionPayload,
)
from senior_contracts.snapshot import RobotPosePayload

from minimal_vehicle.database import Database
from minimal_vehicle.map_storage import Catalog, MapStorage, Receipt, graph_files
from minimal_vehicle.observation_journal import (
    JournalCorruption,
    ObservationCut,
    ObservationJournal,
)
from minimal_vehicle.raster import CellDisplay, Raster, RasterReads, cell_raster
from minimal_vehicle.slam_io import (
    MappedObservation,
    SealedObservations,
    SlamError,
    SlamIO,
    SlamSession,
    occupancy_raster,
)
from minimal_vehicle.stable_checkpoint import (
    FixedCapture,
    observation_metadata,
    verify_observation_context,
)

LOGGER = logging.getLogger(__name__)
MapCommand = (
    MapCalibrateRequest
    | MapCreateRequest
    | MapActivateRequest
    | MapDeleteRequest
    | MapClearRequest
    | MapHomeRequest
)
MapOperationStatus = Literal["running", "succeeded", "failed"]
MAP_COMMANDS = (
    MapCalibrateRequest,
    MapCreateRequest,
    MapActivateRequest,
    MapDeleteRequest,
    MapClearRequest,
    MapHomeRequest,
)
MAP_FAILURES = (OSError, sqlite3.Error, ValueError, RuntimeError)
FULL_SAVE_INTERVAL = 30.0


@dataclass
class JournalWriter:
    map_id: str
    session: SlamSession
    log: ObservationJournal | None = None
    last_batch: SealedObservations | None = None
    committed_w: int = 0
    context: bytes = b""
    awaiting_verification: str | None = None
    awaiting_collection: str | None = None
    sync_failed: bool = False
    expedited: bool = False
    next_source: int | None = None


class Mapping:
    """Own the committed selection and admit one mutation or checkpoint at a time."""

    def __init__(self, storage: MapStorage, slam: SlamIO, catalog: Catalog) -> None:
        self._storage = storage
        self._slam = slam
        self.startup_inputs: asyncio.Event | None = None
        self._catalog = catalog
        self._lock = asyncio.Lock()
        self.initial_recovery_done = asyncio.Event()
        self.localization = "restoring" if catalog.active_id else "ready"
        self._attempt: str | None = None
        self._match_task: asyncio.Task[None] | None = None
        self._changed = asyncio.Event()
        self._display_changed = asyncio.Event()
        self._display_task: asyncio.Task[None] | None = None
        self._preview_owner: tuple[SlamSession, str | None] | None = None
        self._reads: set[RasterReads] = set()
        self._pending: dict[str, tuple[str, asyncio.Task[ErrorCode | None]]] = {}
        self._failures: dict[str, tuple[str, ErrorCode]] = {}
        self._journal: JournalWriter | None = None
        self._journal_lock = asyncio.Lock()
        self._journal_stop = asyncio.Event()
        self._journal_task: asyncio.Task | None = None
        self._closing = False
        self._retired: SlamSession | None = None
        self._runtime_blocked = False
        self._selection_recovery_failed = False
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
    def home(self) -> tuple[RobotPosePayload | None, int]:
        active_id = self._catalog.active_id
        return self._catalog.homes.get(active_id, (None, 0)) if active_id else (None, 0)

    @property
    def observation(self) -> MappedObservation | None:
        """Only the selected backend may overlay a committed grid."""
        session = self._slam.active
        if (
            self.localization != "ready"
            or self.raster is None
            or session is None
            or not session.alive
        ):
            return None
        return session.observation

    @property
    def localization_block_reason(self) -> str | None:
        if self.localization == "unavailable":
            return "current_map_localization_unavailable"
        if self.localization == "manual_required":
            return "localization_pending_calibration"
        if self.localization != "ready":
            return "localization_matching"
        return None

    def _revoke(self) -> None:
        self.localization = "restoring"
        self._attempt = None
        if self._match_task is not None:
            self._match_task.cancel()
            self._match_task = None
        navigation = getattr(self, "navigation", None)
        if navigation is not None:
            navigation.map_changed()

    def _pause_selection(self) -> None:
        self._revoke()
        session = self._slam.active
        # A fresh, empty owner has no pose or archived evidence to reacquire
        # if the selection transaction rolls back.
        if (
            self._journal
            and session
            and (session.observation or getattr(session, "_recovering_pose", False))
        ):
            session.suspend()

    def _restore_selection(self) -> None:
        session = self._slam.active
        if session and session.journal_poisoned:
            self.localization = "unavailable"
        elif session and session.alive and getattr(session, "_recovering_pose", False):
            if self._journal:
                self._begin_match(session)
                return
            self.localization = "unavailable"
        else:
            self.localization = (
                "ready" if (session and session.alive) or not self.ref else "unavailable"
            )
        self.initial_recovery_done.set()

    def _lost(self, session: SlamSession) -> None:
        if self._closing or session is not self._slam.active or self.localization != "ready":
            return
        self._revoke()
        session.suspend()
        if session.journal_poisoned:
            self.localization = "unavailable"
            self._phase = "failed"
            self.initial_recovery_done.set()
            return
        self._begin_match(session)

    def _begin_match(self, session: SlamSession, seed: RobotPosePayload | None = None) -> None:
        self.localization = "local_matching" if seed else "global_matching"
        self._attempt = uuid4().hex
        self._match_task = asyncio.create_task(
            self._match(session, self.ref, self.generation, self._attempt, seed)
        )

    async def _match(
        self,
        session: SlamSession,
        ref: MapRefPayload | None,
        generation: str | None,
        attempt: str,
        seed: RobotPosePayload | None,
    ) -> None:
        def current() -> bool:
            return (
                not self._closing
                and session is self._slam.active
                and self.generation == generation
                and self.ref == ref
                and self._attempt == attempt
            )

        def confirming() -> None:
            if current():
                self.localization = "confirming"

        try:
            confirmed = await session.match(attempt, seed, confirming)
        except (*MAP_FAILURES, KeyError, TypeError):
            LOGGER.exception("Localization could not confirm the selected map")
            confirmed = False
        if not current():
            return
        self._match_task = None
        if confirmed and session.alive and not session.journal_poisoned:
            self.localization = "ready"
            self._changed.set()
        else:
            session.suspend()
            self.localization = (
                "manual_required"
                if session.alive and not session.journal_poisoned
                else "unavailable"
            )
        self.initial_recovery_done.set()

    def catalog(self, robot_id: str) -> MapCatalogData:
        ref = self.ref
        state: Literal["none", "ready", "matching", "pending_calibration"] = (
            "none" if ref is None else "ready" if self.raster is not None else "matching"
        )
        # The selected map can fail while the map management service is healthy.
        session = self._slam.active
        isolated = self._selection_recovery_failed or (
            session is not None and session.journal_poisoned
        )
        phase = "failed" if self._journal and self._journal.sync_failed else self._phase
        if isolated and phase != "loading":
            phase = "failed"
        if ref and self.localization != "ready":
            state = "pending_calibration" if self.localization == "manual_required" else "matching"
            if phase not in ("failed", "loading"):
                phase = state
        if self.localization == "unavailable" and phase != "failed":
            phase = "unavailable"
        return MapCatalogData(
            robot_id=robot_id,
            entries=list(self._catalog.entries.values()),
            selection=MapSelectionPayload(
                map_ref=ref, generation=self._catalog.generation, state=state
            ),
            runtime_available=(
                not self._closing
                and self._retired is None
                and not self._runtime_blocked
                and (self.localization != "unavailable" or isolated)
            ),
            phase=phase,
        )

    def open_reads(self, epoch: int) -> RasterReads:
        reads = RasterReads(epoch)
        reads.select(self.generation)
        self._reads.add(reads)
        return reads

    def close_reads(self, reads: RasterReads) -> None:
        reads.clear()
        self._reads.discard(reads)

    async def run(self, *, initial_matching_complete=None) -> None:
        """Restore the selected graph, then process only the latest SDK sample."""
        self._display_task = asyncio.create_task(self._refresh_display())
        if self._slam.native:
            self._journal_task = asyncio.create_task(self._flush_journal())
        async with self._lock:
            active = self._catalog.entries.get(self._catalog.active_id)
            if active is not None:
                try:
                    session, raster, writer = await self._start(
                        active.map_ref.map_id, active.checkpoint_id is not None
                    )
                    self._select(self._catalog, session, raster, writer)
                except MAP_FAILURES:
                    LOGGER.exception("Could not restore the selected map")
                    self.localization = "unavailable"
                    self._phase = "failed"
            if self._match_task is None:
                self.initial_recovery_done.set()
        # A switch can supersede the first attempt. Wait outside the transaction
        # lock for the current selection to finish, or for close to wake us.
        await self.initial_recovery_done.wait()
        if not self._closing and initial_matching_complete is not None:
            initial_matching_complete()
        while not self._closing:
            await self._changed.wait()
            self._changed.clear()
            async with self._lock:
                if not self._closing:
                    await self._save_latest()

    async def close(self) -> None:
        """Finish admitted transactions before releasing the SLAM process."""
        self._closing = True
        self.initial_recovery_done.set()
        self._journal_stop.set()
        self._cancel_save_timer()
        self._changed.set()
        self._display_changed.set()
        if self._display_task is not None:
            await self._display_task
        if self._journal_task is not None:
            await self._journal_task
        await asyncio.gather(*(task for _, task in self._pending.values()), return_exceptions=True)
        async with self._lock:
            if self._retired is not None:
                await self._retired.close()
                self._retired = None
            if self._match_task is not None:
                self._match_task.cancel()
                await asyncio.gather(self._match_task, return_exceptions=True)
            await self._slam.close()

    async def _start(
        self, map_id: str, restoring: bool
    ) -> tuple[SlamSession, Raster | None, JournalWriter | None]:
        if self.startup_inputs is not None and not self.startup_inputs.is_set():
            raise SlamError("Waiting for fused startup inputs")
        with TemporaryDirectory(prefix="minimal-vehicle-restore-") as temp:
            prefix = Path(temp) / "map"
            if self._slam.native:
                return await self._start_native(map_id, restoring, prefix)
            if restoring:
                try:
                    await asyncio.to_thread(self._storage.extract_graph, map_id, prefix)
                except MAP_FAILURES as exc:
                    self._isolate_selection(map_id, exc)
                    raise
            return await self._start_backend(map_id, prefix if restoring else None)

    async def _start_backend(
        self, map_id: str, graph: Path | None
    ) -> tuple[SlamSession, Raster | None, None]:
        session = await self._slam.start(graph, self._changed.set)
        try:
            if session.restored_fixed is not None:
                return session, session.restored_fixed.raster, None
            if graph is None:
                return session, None, None
            if session.latest is None:
                raise SlamError("SLAM did not render the restored graph")
            raster = await asyncio.to_thread(occupancy_raster, session.latest)
            return session, raster, None
        except BaseException as exc:
            await self._release(session)
            if graph is not None:
                self._isolate_selection(map_id, exc)
            raise

    async def _prepare_native_restore(self, map_id: str, restoring: bool, prefix: Path):
        saved = (
            await asyncio.to_thread(self._storage.read_checkpoint, map_id) if restoring else None
        )
        cut = None
        if saved is not None:
            await asyncio.to_thread(self._stage_native_restore, saved, prefix)
            if saved.observation_cut is not None:
                context = saved.observation_context
                if not context:
                    raise SlamError(
                        "saved observation stream requires native restore with a v2 continuation"
                    )
                cut = verify_observation_context(
                    context, saved.fixed, saved.observation_cut.watermark
                )
                if cut.runtime is None or saved.runtime is None:
                    raise SlamError(
                        "historical observation cut requires native restore evidence with runtime"
                    )
            else:
                raise SlamError("saved map lacks a verified observation cut")

        # Creation precedes its INSERT; maps.generation starts at zero. For all
        # existing maps read the content generation from SQLite, never from the selection counter.
        generation, log, batches = 0, None, ()
        baseline = cut.watermark if cut else 0
        if map_id in self._catalog.entries:
            async with self._journal_lock:
                log = await asyncio.to_thread(self._storage.open_journal, map_id, baseline)
                generation = log.synced_cut().generation
                batches = await asyncio.to_thread(log.replay_batches)
                if (batches[-1][-1].sequence if batches else baseline) != log.committed_through:
                    raise JournalCorruption(
                        "replay batches do not reach the synchronized journal frontier"
                    )
                if cut is not None:
                    cut.check_map(map_id, generation)
        if batches:
            first = batches[0][0]
            try:
                meta = observation_metadata(first.payload, first.sequence)
            except ValueError as exc:
                raise JournalCorruption(
                    "invalid stored observation at the replay frontier"
                ) from exc
            if (
                meta.get("map_id") != map_id
                or type(meta.get("content_generation")) is not int
                or meta["content_generation"] != generation
            ):
                raise JournalCorruption(
                    "existing journal tail requires native replay with matching content identity"
                )
        return saved, cut, generation, log, batches

    def _isolate_selection(self, map_id: str, exc: BaseException) -> None:
        # A rejected switch must not mark the previous live selection as broken.
        if self._slam.active is None and self._catalog.active_id == map_id:
            self._selection_recovery_failed = True
        if isinstance(exc, (TypeError, KeyError, OverflowError)):
            raise SlamError("malformed map recovery evidence") from exc

    async def _release(self, session: SlamSession) -> None:
        # Keep the handle and fence later starts if cleanup cannot finish.
        self._retired = session
        await session.close()
        self._retired = None

    async def _start_native(self, map_id: str, restoring: bool, prefix: Path):
        try:
            saved, cut, generation, log, batches = await self._prepare_native_restore(
                map_id, restoring, prefix
            )
        except (*MAP_FAILURES, TypeError, KeyError, OverflowError) as exc:
            self._isolate_selection(map_id, exc)
            raise

        # Owner startup is independent of the selected map's recovery evidence.
        session = await self._slam.start(None, self._changed.set)
        try:
            baseline = cut.watermark if cut else 0
            context = saved.observation_context if cut else b""
            last_record = context[4 + int.from_bytes(context[:4], "little") :] if cut else None
            await session.resume_journal(
                map_id, generation, prefix if cut else None, cut, last_record, batches
            )
            writer = JournalWriter(
                map_id,
                session,
                log=log,
                committed_w=baseline,
                context=context,
                awaiting_collection=saved.checkpoint_id if cut else None,
                next_source=(log.committed_through if log else 0) + 1,
            )
            raster = session.restored_fixed.raster if session.restored_fixed else None
            return session, raster, writer
        except BaseException as exc:
            # At boot the verified published raster can remain readable without a live mapper.
            restored = session.restored_fixed
            if (
                cut
                and restored
                and saved
                and self._slam.active is None
                and self._catalog.active_id == map_id
                and self._catalog.entries[map_id].checkpoint_id == saved.checkpoint_id
                and restored.raster.grid_id == saved.grid_id
                and restored.fixed == saved.fixed
            ):
                self.raster = restored.raster
            await self._release(session)
            self._isolate_selection(map_id, exc)
            raise

    @staticmethod
    def _stage_native_restore(saved, prefix: Path) -> None:
        posegraph, data = graph_files(prefix)
        posegraph.write_bytes(saved.posegraph)
        data.write_bytes(saved.scan_data)
        if saved.fixed is not None:
            saved.fixed.stage_restore(prefix)
        if saved.runtime is not None:
            prefix.with_suffix(".runtime").write_bytes(saved.runtime)

    def _select(
        self,
        catalog: Catalog,
        session: SlamSession | None,
        raster: Raster | None,
        writer: JournalWriter | None = None,
    ) -> None:
        previous = self._slam.active
        if previous is not None:
            previous.display_changed = None
            previous.localization_lost = None
        self._preview_owner = None
        if self.localization != "restoring":
            self._revoke()
        self._catalog = catalog
        self._selection_recovery_failed = False
        self.localization = "ready"
        self._slam.active = session
        self._journal = writer
        if session is not None:
            session.display_changed = self._display_changed.set
            if writer is not None:
                session.localization_lost = self._lost
                if getattr(session, "_recovering_pose", False):
                    self._begin_match(session)
            elif getattr(session, "_recovering_pose", False):
                self.localization = "unavailable"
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
        # Clearing a selected map briefly has no owner while the new one starts.
        if self._match_task is None and (session is not None or not catalog.active_id):
            self.initial_recovery_done.set()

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

    async def _flush_journal(self) -> None:
        while not self._closing:
            try:
                await asyncio.wait_for(self._journal_stop.wait(), 1.0)
                return
            except asyncio.TimeoutError:
                pass
            writer = self._journal
            if writer is None or writer.session.cell_owner is False or not writer.session.alive:
                continue
            try:
                try:
                    async with self._journal_lock:
                        await self._drain_batch(writer)
                finally:
                    # A full disk can prevent append until collection succeeds. Do
                    # not wait behind a busy save or selection in the one-second drain.
                    if (
                        (writer.awaiting_verification or writer.awaiting_collection)
                        and not self._lock.locked()
                        and not writer.session.journal_poisoned
                    ):
                        async with self._lock, self._journal_lock:
                            await self._verify_commit(writer)
                writer.sync_failed = False
            except MAP_FAILURES:
                if self._journal is writer and not writer.sync_failed:
                    LOGGER.exception("Could not synchronize the selected observation journal")
                writer.sync_failed = True

    async def _drain_batch(self, writer: JournalWriter) -> None:
        # Both timed and forced drains use the same append lock.
        if self._journal is not writer:
            return
        if writer.log is None:
            log = await asyncio.to_thread(self._storage.open_journal, writer.map_id)
            if log.committed_through:
                raise SlamError("new native owner cannot append to an existing observation stream")
            writer.log = log
        if self._journal is not writer:
            return
        batch = await writer.session.drain_observations()
        if self._journal is not writer or not batch.records:
            return
        if writer.next_source is not None and batch.first != writer.next_source:
            writer.session.journal_poisoned = True
            self._lost(writer.session)
            self._changed.set()
            raise SlamError("first live source does not follow the verified replay frontier")
        if writer.last_batch is None or writer.last_batch.digest != batch.digest:
            await asyncio.to_thread(writer.log.append, batch.first, batch.records)
            writer.last_batch = batch
            writer.next_source = None
            if self._journal is writer and writer.log.checkpoint_due and not writer.expedited:
                # Expedite once per cut without defeating retry backoff.
                writer.expedited = True
                self._cancel_save_timer()
                self._save_not_before = 0.0
            if self._journal is writer:
                self._changed.set()
        if self._journal is writer and writer.session.alive:
            # A lost ACK may replay the same immutable sealed batch.
            writer.session.acknowledge_observations(batch.last)

    async def _cover_cut(
        self, writer: JournalWriter, frozen: FixedCapture
    ) -> tuple[ObservationCut, bytes]:
        native = frozen.journal_cut
        if native is None or native.runtime is None:
            raise SlamError("missing native runtime observation cut")
        session = writer.session
        deadline = asyncio.get_running_loop().time() + session.service_timeout
        async with self._journal_lock:
            while writer.log is None or writer.log.committed_through < native.watermark:
                session.require_clean_journal()
                if asyncio.get_running_loop().time() >= deadline:
                    raise SlamError("journal did not reach the frozen native watermark")
                await self._drain_batch(writer)
                if writer.log.committed_through < native.watermark:
                    await asyncio.sleep(0.02)
            session.require_clean_journal()
            if native.owner_id != session.journal_owner:
                raise SlamError("native cut and journal belong to different owners")
            cut = writer.log.synced_cut(native.watermark)
            last = writer.last_batch
            if last is not None and last.first <= cut.watermark <= last.last:
                record = last.records[cut.watermark - last.first]
            elif native.watermark == writer.committed_w and writer.context:
                size = int.from_bytes(writer.context[:4], "little")
                record = writer.context[4 + size :]
            else:
                records = await asyncio.to_thread(writer.log.read_after, native.watermark - 1)
                if not records or records[0].sequence != native.watermark:
                    raise SlamError("missing terminal observation for frozen native cut")
                record = records[0].payload
            return cut, native.bind_record(record)

    async def _verify_commit(self, writer: JournalWriter) -> None:
        # Selection/publication and journal locks fence the pointer through unlink.
        key = writer.awaiting_verification or writer.awaiting_collection
        if key is None or self._journal is not writer:
            return
        stored = await asyncio.to_thread(self._storage.read_checkpoint, writer.map_id)
        writer.session.require_clean_journal()
        if (
            stored.checkpoint_id != key
            or stored.observation_cut != writer.log.synced_cut(writer.committed_w)
            or stored.runtime is None
            or stored.observation_context != writer.context
        ):
            raise SlamError("committed checkpoint differs from frozen observation cut")
        native = verify_observation_context(writer.context, stored.fixed, writer.committed_w)
        if native.runtime is None or native.owner_id != writer.session.journal_owner:
            raise SlamError("committed runtime cut belongs to a different observation owner")
        writer.awaiting_verification = None
        writer.awaiting_collection = key
        self._changed.set()  # A failed unlink must not hold up the next eligible checkpoint.
        # collect() can fsync an uncertain append and advance D before drain
        # caches its seal. Keep those bytes for an exact retry and ACK.
        replayed = (writer.next_source or 1) - 1
        retryable_through = writer.last_batch.last if writer.last_batch else replayed
        if writer.committed_w <= retryable_through:
            await asyncio.to_thread(writer.log.collect, writer.committed_w)
            writer.awaiting_collection = None
        self._phase = "mapping"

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
        if self.localization != "ready":
            return
        session = self._slam.active
        if session is None:
            return
        if not session.alive:
            self._cancel_save_timer()
            self._phase = "failed"
            return
        cell_owner = session.cell_owner is True
        writer = self._journal if cell_owner else None
        if self._journal is not None and session.journal_poisoned:
            self._phase = "failed"
            return
        if writer and writer.awaiting_verification:
            return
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
            elif (
                saved is not None
                and hint[0] == saved[0]
                and hint[1:] <= saved[1:]
                and not (
                    writer and writer.log and writer.log.committed_through > writer.committed_w
                )
            ):
                return
            if cell_owner:
                if loop.time() < self._save_not_before:
                    self._wake_at_save_deadline()
                    return
                self._cancel_save_timer()
                if session.pending_serialization is not None:
                    return  # Its terminal response or the owner's exit wakes the writer.
            entry = self._catalog.entries[self._catalog.active_id]
            initial_home = session.first_pose
            if entry.checkpoint_id is None and self.home[0] is None and initial_home is None:
                return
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
                    journal_args = {}
                    if writer:
                        cut, context = await self._cover_cut(writer, frozen)
                        journal_args = dict(
                            observation_cut=cut,
                            observation_context=context,
                            before_commit=session.require_clean_journal,
                        )
                    self._catalog = await asyncio.to_thread(
                        self._storage.save_fixed,
                        map_id,
                        raster,
                        prefix,
                        frozen.fixed,
                        **journal_args,
                        expected_checkpoint_id=entry.checkpoint_id,
                        expected_generation=self._catalog.generation,
                        initial_home=initial_home,
                    )
                    self._saved_fixed = frozen.fixed.identity
                    if cell_owner:
                        self._save_not_before = loop.time() + FULL_SAVE_INTERVAL
                        self._retry_delay = 1.0
                    if writer:
                        writer.committed_w, writer.context = cut.watermark, context
                        writer.expedited = False
                        writer.awaiting_verification = self._catalog.entries[map_id].checkpoint_id
                        try:
                            async with self._journal_lock:
                                await self._verify_commit(writer)
                        except MAP_FAILURES:
                            LOGGER.exception(
                                "Committed observation cut awaits readback or journal collection"
                            )
                            self._phase = "failed"
                            return
                        if writer.log.committed_through > cut.watermark:
                            self._changed.set()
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
                        initial_home=initial_home,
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
            await asyncio.to_thread(self._storage.record_receipt, receipt)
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
        if isinstance(request, MapCalibrateRequest):
            body = request.payload.body
            session = self._slam.active
            if (
                self.ref is None
                or body.map_id != self.ref.map_id
                or body.reference_revision != self.ref.reference_revision
            ):
                return ErrorCode.CONFLICT
            if self.localization != "manual_required" or not session or not session.alive:
                return ErrorCode.UNAVAILABLE
            # This receipt attests admission only. The selected map, Home and
            # its generation stay unchanged while the private search runs.
            await asyncio.to_thread(
                self._storage.record_receipt,
                Receipt(payload.operation_id, fingerprint, current.generation, map_id=body.map_id),
            )
            self._begin_match(session, RobotPosePayload(x=body.x, y=body.y, yaw=body.yaw))
            return None
        if isinstance(request, MapHomeRequest):
            body = request.payload.body
            entry = current.entries.get(body.map_id)
            if (
                entry is None
                or current.active_id != body.map_id
                or entry.map_ref.reference_revision != body.reference_revision
                or self.home[1] != body.expected_home_revision
            ):
                return ErrorCode.CONFLICT
            self._catalog = await asyncio.to_thread(
                self._storage.set_home,
                body.map_id,
                RobotPosePayload(x=body.x, y=body.y, yaw=body.yaw),
                Receipt(payload.operation_id, fingerprint, current.generation),
                expected_revision=body.expected_home_revision,
            )
            self._changed.set()
            return None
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
                selecting = (
                    active_id != current.active_id
                    or previous is None
                    or not previous.alive
                    or previous.journal_poisoned
                )

        generation = current.generation + int(selecting)
        receipt = Receipt(payload.operation_id, fingerprint, generation)
        candidate, raster, writer = None, None, None
        if selecting:
            self._pause_selection()
            self._phase = "loading"
        try:
            if selecting and active_id is not None:
                entry = current.entries.get(active_id)
                candidate, raster, writer = await self._start(
                    active_id, entry is not None and entry.checkpoint_id is not None
                )
            catalog = await asyncio.to_thread(
                self._storage.change, active_id, receipt, create=create, delete=delete
            )
        except BaseException:
            try:
                if candidate is not None:
                    await self._release(candidate)
            finally:
                if selecting:
                    self._phase = "failed"
                    self._restore_selection()
            raise
        if selecting:
            self._select(catalog, candidate, raster, writer)
            if previous is not None:
                try:
                    await self._release(previous)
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
        self._pause_selection()
        try:
            catalog = await asyncio.to_thread(
                self._storage.clear, body.map_id, receipt, expected_generation=current.generation
            )
        except BaseException:
            self._restore_selection()
            raise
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
            candidate, raster, writer = await self._start(body.map_id, False)
            self._runtime_blocked = False
            self._select(catalog, candidate, raster, writer)
            await asyncio.to_thread(self._storage.complete_clear, receipt)
        except BaseException:
            # A failed close is quarantined: no further operation may start a
            # second owner. A late callback only wakes an empty/new selection.
            self._phase = "failed"
            if self._slam.active is None:
                self.localization = "unavailable"
                self.initial_recovery_done.set()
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
