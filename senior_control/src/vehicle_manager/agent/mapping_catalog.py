"""Management catalog reads and lifecycle RPCs, over the existing local connections.

Metadata is read from its functional owner's tables in the manager database;
physical graph/localization effects stay with the registered mapping runtime.
No directory-only edit is acknowledged as starting a SLAM session.
"""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
from typing import TYPE_CHECKING, Literal, overload

from vehicle_core.errors import DomainError, ErrorCode
from vehicle_core.ipc_models import IpcFailure
from vehicle_core.map_messages import (
    ActiveMapRequest,
    BackendStopRequest,
    CatalogRequest,
    ManifestRequest,
    MapCalibrationRequest,
    MapClearRequest,
    MapCreateRequest,
    MapExportRequest,
    MapHomeRequest,
    MapImportRequest,
    MapOperationReply,
    MapStatusRequest,
    MapTargetRequest,
    MapWriteRequest,
    TileRequest,
    VersionedActiveMapReply,
    VersionedManifestReply,
    VersionedTileReply,
)
from vehicle_core.state_messages import PoseReply, PoseRequest, StateReply, StateRequest
from vehicle_core.values import MapRef, Pose2D
from vehicle_manager.agent.dispatcher import HomePort
from vehicle_manager.agent.local_clients import LocalClient
from vehicle_manager.storage.bindings import Database
from vehicle_manager.storage.domain_bindings import WaypointStore

if TYPE_CHECKING:
    from senior_mapping.active import ActiveMap
    from senior_mapping.catalog_api import CatalogEndpoint, MapCommand
    from senior_mapping.references import FixedSnapshot, SlamSnapshot
    from senior_mapping.runtime import MappingRuntime

    from vehicle_core.values import MapRef, Pose2D

from pydantic import ValidationError
from senior_contracts.wire import (
    MapCalibrationBody,
    MapCatalogReply,
    MapCreateBody,
    MapHomeBody,
    MapPhase,
    MapRuntimeStatus,
    MapTargetBody,
)

from vehicle_core.ipc import IpcError


class RemoteMapRuntime:
    def __init__(self, reads: LocalClient, writes: LocalClient) -> None:
        self._reads, self._writes = reads, writes
        self.phase: MapPhase = "unavailable"

    async def refresh(self) -> None:
        self.phase = "unavailable"
        try:
            reply = await self._reads.map_status(MapStatusRequest(v=1))
        except (IpcError, OSError, ValidationError):
            return
        if not isinstance(reply, IpcFailure):
            self.phase = reply.phase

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
        if kind == "map.create" and isinstance(body, MapCreateBody):
            request: MapWriteRequest = MapCreateRequest(
                v=1,
                operation_id=operation_id,
                name=body.name,
                expected_generation=body.expected_generation,
            )
        elif kind == "map.home" and isinstance(body, MapHomeBody):
            request = MapHomeRequest(
                v=1,
                operation_id=operation_id,
                map_id=body.map_id,
                reference_revision=body.reference_revision,
                expected_generation=body.expected_generation,
                x=body.x,
                y=body.y,
                yaw=body.yaw,
                expected_home_revision=body.expected_home_revision,
            )
        elif kind == "map.calibrate" and isinstance(body, MapCalibrationBody):
            request = MapCalibrationRequest(
                v=1,
                operation_id=operation_id,
                map_id=body.map_id,
                reference_revision=body.reference_revision,
                expected_generation=body.expected_generation,
                x=body.x,
                y=body.y,
                yaw=body.yaw,
            )
        elif (kind == "map.activate" or kind == "map.delete") and isinstance(body, MapTargetBody):
            request = MapTargetRequest(
                v=1,
                type=kind,
                operation_id=operation_id,
                map_id=body.map_id,
                reference_revision=body.reference_revision,
                expected_generation=body.expected_generation,
            )
        else:
            raise DomainError(ErrorCode.VALIDATION, "map command body mismatch")
        reply = await self._writes.map_write(request)
        if isinstance(reply, IpcFailure):
            try:
                code = ErrorCode(reply.error)
            except ValueError:
                code = ErrorCode.UNAVAILABLE
            raise DomainError(code, "map operation rejected")
        if reply.operation_id != operation_id:
            raise DomainError(ErrorCode.OPERATION_UNKNOWN, "map acknowledgement identity changed")


class MappingRequests:
    def __init__(
        self,
        endpoint: CatalogEndpoint,
        runtime: RemoteMapRuntime,
        reads: LocalClient,
        writes: LocalClient,
    ) -> None:
        self._endpoint, self._runtime, self._reads, self._writes = endpoint, runtime, reads, writes

    async def catalog(self, request: CatalogRequest) -> MapCatalogReply | IpcFailure:
        await self._runtime.refresh()
        return await self._endpoint.read_catalog(request)

    async def map_status(self, request: MapStatusRequest) -> MapRuntimeStatus | IpcFailure:
        return await self._reads.map_status(request)

    async def map_write(self, request: MapWriteRequest) -> MapOperationReply | IpcFailure:
        if isinstance(request, (MapExportRequest, MapImportRequest, MapClearRequest)):
            return await self._writes.map_write(request)
        await self._runtime.refresh()
        return await self._endpoint.map_write(request)

    async def active(self, request: ActiveMapRequest) -> VersionedActiveMapReply | IpcFailure:
        return await self._reads.active(request)

    async def manifest(self, request: ManifestRequest) -> VersionedManifestReply | IpcFailure:
        return await self._reads.manifest(request)

    async def tile(self, request: TileRequest) -> VersionedTileReply | IpcFailure:
        return await self._reads.tile(request)


async def mapping_requests(
    database: Database,
    reads: LocalClient,
    writes: LocalClient,
    *,
    robot_id: str,
    root: Path | None = None,
    waypoints: WaypointStore | None = None,
    checkpoint_delay_s: float = 10.0,
) -> MappingRequests | ProductionMappingRequests | None:
    try:
        from senior_mapping.catalog import MapCatalog
        from senior_mapping.catalog_api import CatalogEndpoint
    except ModuleNotFoundError as exc:
        if exc.name not in {
            "senior_mapping",
            "senior_mapping.catalog",
            "senior_mapping.catalog_api",
        }:
            raise
        # //Compatible: installing management without optional mapping keeps original ports.
        return None
    catalog = MapCatalog(database, robot_id=robot_id)
    if root is not None and waypoints is not None:
        import uuid

        from senior_mapping.native_session import NativeMappingBackend
        from senior_mapping.runtime import MappingRuntime

        await catalog.prepare()
        current = await waypoints.home()
        home_id = (
            current.waypoint.id
            if current is not None
            else uuid.uuid5(uuid.NAMESPACE_URL, "senior-home:" + robot_id).hex
        )
        native = NativeMappingBackend(
            writes.transport,
            catalog,
            root,
            robot_id=robot_id,
            home=MappingHome(waypoints, robot_id, lock=database.home_target_lock(robot_id)),
            home_id=home_id,
            max_delay_s=checkpoint_delay_s,
        )
        native_runtime = MappingRuntime(
            catalog, native, restore_required=(await catalog.selection()).generation > 0
        )
        endpoint = CatalogEndpoint(catalog, robot_id=robot_id, runtime=native_runtime)
        return ProductionMappingRequests(endpoint, native_runtime, reads, writes, native.home)
    # //Compatible: read-only injected ports retain the original remote lifecycle adapter.
    await catalog.prepare_reader()
    runtime = RemoteMapRuntime(reads, writes)
    endpoint = CatalogEndpoint(catalog, robot_id=robot_id, runtime=runtime)
    return MappingRequests(endpoint, runtime, reads, writes)


class ProductionMappingRequests:
    """Management persistence and ingestion, with ROS over local IPC."""

    def __init__(
        self,
        endpoint: CatalogEndpoint,
        runtime: MappingRuntime,
        reads: LocalClient,
        writes: LocalClient,
        home: MappingHome,
    ) -> None:
        self._endpoint, self._runtime = endpoint, runtime
        self._reads, self._writes = reads, writes
        self._home = home
        self._runtime.phase = "unavailable"
        self._stopping = False

    def coordinate_home(self, port: HomePort) -> HomePort:
        coordinator = self._home

        class Home:
            async def home_revision(self) -> int:
                return await port.home_revision()

            async def set_current(self, expected_revision: int) -> int:
                async with coordinator.transaction():
                    return await port.set_current(expected_revision)

        return Home()

    async def run(self) -> None:
        try:
            while not self._stopping:
                revoked = asyncio.Event()
                worker = asyncio.create_task(self._run_ingestion(revoked))
                probe = asyncio.create_task(self._runtime.watch_probe())
                try:
                    while True:
                        done, _ = await asyncio.wait(
                            (worker, probe), return_when=asyncio.FIRST_COMPLETED
                        )
                        if worker in done:
                            await worker
                            return
                        failure = probe.result()
                        if failure is None:
                            return
                        if self._runtime.probe_current(failure):
                            break
                        probe = asyncio.create_task(self._runtime.watch_probe())
                    revoked.set()
                    worker.cancel()
                    await asyncio.gather(worker, return_exceptions=True)
                    if not self._stopping:
                        await self._runtime.failed_session(
                            DomainError(ErrorCode.UNAVAILABLE, "mapping owner did not respond"),
                            probe=failure,
                        )
                finally:
                    # //Compatible: Python 3.10 wait_for can swallow a cancellation
                    # when the IPC reply completes in the same turn.
                    revoked.set()
                    worker.cancel()
                    probe.cancel()
                    await asyncio.gather(worker, probe, return_exceptions=True)
        finally:
            self._stopping = True

    async def _run_ingestion(self, revoked: asyncio.Event) -> None:
        import asyncio
        import logging

        from vehicle_core.errors import DomainError

        # The application formatter drops exception messages and unknown fields.
        # This local JSON sink keeps only the explicit mapping failure diagnostic.
        failure_logger = logging.Logger(__name__ + ".mapping_failure", level=logging.ERROR)
        failure_logger.addHandler(logging.StreamHandler())
        last_failure: tuple[str, str] | None = None

        def log_failure(stage: str, error: Exception, previous_phase: str) -> None:
            nonlocal last_failure
            reasons = []
            cause: BaseException | None = error
            for _ in range(4):
                if cause is None:
                    break
                reasons.append(
                    {
                        "error_type": type(cause).__name__,
                        "error_code": getattr(getattr(cause, "code", None), "value", None),
                        "detail": str(cause),
                    }
                )
                next_cause = cause.__cause__
                if next_cause is None and not cause.__suppress_context__:
                    next_cause = cause.__context__
                cause = next_cause
            signature = stage, json.dumps(reasons, ensure_ascii=False)
            if signature == last_failure:
                return
            last_failure = signature
            failure_logger.error(
                json.dumps(
                    {
                        "level": "ERROR",
                        "event": "mapping_runtime_failed",
                        "stage": stage,
                        "phase": self._runtime.phase,
                        "previous_phase": previous_phase,
                        **reasons[0],
                        "causes": reasons[1:],
                    },
                    ensure_ascii=False,
                )
            )

        # Do not advertise the new lifecycle before the actual ROS adapter is available.
        self._runtime.phase = "unavailable"
        while not self._stopping and not revoked.is_set():
            try:
                if await self._runtime.backend.stopped():
                    reply = await self._writes.backend_stop(BackendStopRequest(v=1))
                    if not isinstance(reply, IpcFailure):
                        break
            except (IpcError, OSError, DomainError):
                if self._stopping or revoked.is_set():
                    raise asyncio.CancelledError from None
                logging.getLogger(__name__).debug("Mapping adapter not ready", exc_info=True)
            await asyncio.sleep(1)
        if self._stopping or revoked.is_set():
            raise asyncio.CancelledError
        self._runtime.phase = "idle"
        try:
            await self._runtime.restore()
        except (IpcError, OSError, DomainError) as exc:
            if self._stopping or revoked.is_set():
                raise asyncio.CancelledError from exc
            previous_phase: MapPhase = self._runtime.phase
            self._runtime.last_error = exc
            self._runtime.phase = "failed"
            log_failure("restore", exc, previous_phase)
        loop = asyncio.get_running_loop()
        checked_at = 0.0
        stage = "backend_status"

        async def update() -> None:
            nonlocal checked_at, stage
            stage = "backend_status"
            now = loop.time()
            if now - checked_at >= 1:
                await self._runtime.backend.stopped()
                checked_at = now
            stage = "ingest"
            if self._runtime.recovery_pending:
                await self._runtime.recover_saved()
            else:
                await self._runtime.ingest(None)

        while True:
            if self._stopping or revoked.is_set():
                raise asyncio.CancelledError
            operation = asyncio.create_task(update())
            try:
                while True:
                    done, _ = await asyncio.wait((operation,), timeout=0.2)
                    if revoked.is_set():
                        raise asyncio.CancelledError
                    if done:
                        operation.result()
                    # Waits for ROS and checkpoint I/O do not block the catalog loop.
                    self._runtime.report_progress(loop.time())
                    if done:
                        break
                last_failure = None
            except (IpcError, OSError, DomainError) as exc:
                if self._stopping or revoked.is_set():
                    raise asyncio.CancelledError from exc
                previous_phase = self._runtime.phase
                operation.cancel()
                await asyncio.gather(operation, return_exceptions=True)
                await self._runtime.failed_session(exc)
                log_failure(stage, exc, previous_phase)
            finally:
                if not operation.done():
                    operation.cancel()
                    await asyncio.gather(operation, return_exceptions=True)
            await asyncio.sleep(0.05)

    async def close(self) -> None:
        self._stopping = True
        await self._runtime.close()

    async def catalog(self, request: CatalogRequest) -> MapCatalogReply | IpcFailure:
        return await self._endpoint.read_catalog(request)

    async def map_status(self, request: MapStatusRequest) -> MapRuntimeStatus | IpcFailure:
        return await self._endpoint.map_status(request)

    async def map_write(self, request: MapWriteRequest) -> MapOperationReply | IpcFailure:
        if isinstance(request, MapExportRequest):
            from senior_mapping.native_session import NativeMappingBackend, NativeSession

            try:
                session, backend = self._runtime._session, self._runtime.backend
                ref = MapRef(request.map_id, request.reference_revision)
                if session is None or ref != session.entry.map_ref:
                    raise DomainError(ErrorCode.CONFLICT, "export needs the selected owner cut")
                if not isinstance(session, NativeSession) or not isinstance(
                    backend, NativeMappingBackend
                ):
                    raise DomainError(ErrorCode.UNAVAILABLE, "native export owner unavailable")
                destination = Path(request.path)
                root = backend.root.parent / "map-transfer"
                if (
                    not destination.is_absolute()
                    or destination.parent != root
                    or destination.resolve() != destination
                    or root.is_symlink()
                ):
                    raise DomainError(ErrorCode.VALIDATION, "export path escapes map-transfer")
                root.mkdir(mode=0o700, parents=True, exist_ok=True)
                await session.export_bundle(destination)
                return MapOperationReply(v=1, operation_id=request.operation_id)
            except DomainError as exc:
                return IpcFailure(v=1, error=exc.code.value)
            except (ValueError, OSError):
                return IpcFailure(v=1, error="validation")
        if isinstance(request, (MapImportRequest, MapClearRequest)):
            return await self._writes.map_write(request)
        return await self._endpoint.map_write(request)

    async def active(self, request: ActiveMapRequest) -> VersionedActiveMapReply | IpcFailure:
        from senior_mapping.workspace import WorkspaceMap

        if self._runtime.owns_reference:
            return WorkspaceMap(self._runtime.grid).active(request)
        return await self._reads.active(request)

    async def manifest(self, request: ManifestRequest) -> VersionedManifestReply | IpcFailure:
        from senior_mapping.workspace import WorkspaceMap

        if self._runtime.owns_reference:
            return WorkspaceMap(self._runtime.grid).manifest(request)
        return await self._reads.manifest(request)

    async def tile(self, request: TileRequest) -> VersionedTileReply | IpcFailure:
        from senior_mapping.workspace import WorkspaceMap

        if self._runtime.owns_reference:
            return WorkspaceMap(self._runtime.grid).tile(request)
        return await self._reads.tile(request)

    def state_requests(self, client: LocalClient) -> LocalClient:
        owner = self

        class State(LocalClient):
            async def state(self, request: StateRequest) -> StateReply | IpcFailure:
                reply = await client.state(request)
                if isinstance(reply, IpcFailure) or not owner._runtime.owns_reference:
                    return reply
                raw = reply.model_copy(deep=True)
                grid = owner._runtime.grid()
                ref, generation = (
                    (None if grid is None else grid.map_ref),
                    owner._runtime.map_generation,
                )
                if (
                    grid is not None
                    and ref is not None
                    and generation is not None
                    and raw.map_id == ref.map_id
                    and raw.reference_revision == ref.reference_revision
                    and raw.map_generation == generation
                ):
                    raw.map_grid_id = grid.grid_id
                    return raw
                raw.map_id = grid.map_ref.map_id if grid else None
                raw.reference_revision = grid.map_ref.reference_revision if grid else None
                raw.map_grid_id = grid.grid_id if grid else None
                raw.map_generation, raw.localization_generation = None, None
                raw.localized, raw.navigation_ready = False, False
                raw.robot_pose, raw.route_progress = None, None
                raw.navigation_block_reason = "active mapping has no qualified navigation raster"
                return raw

            async def pose(self, request: PoseRequest) -> PoseReply | IpcFailure:
                raw = await client.pose(request)
                if isinstance(raw, IpcFailure):
                    return raw
                if owner._runtime.owns_reference:
                    grid = owner._runtime.grid()
                    if (
                        grid is None
                        or owner._runtime.map_generation is None
                        or raw.map_id != grid.map_ref.map_id
                        or raw.reference_revision != grid.map_ref.reference_revision
                        or raw.map_generation != owner._runtime.map_generation
                    ):
                        return IpcFailure(v=1, error="unavailable")
                return raw

        return State(client.transport)


class MappingHome:
    """Keep one canonical live Home; each checkpoint retains its frozen map binding."""

    def __init__(
        self, waypoints: WaypointStore, robot_id: str, *, lock: asyncio.Lock | None = None
    ) -> None:
        self.points, self.robot_id = waypoints, robot_id
        self._revision: int | None = None
        self._capture_revision: int | None = None
        self._lock = lock if lock is not None else asyncio.Lock()

    def transaction(self) -> asyncio.Lock:
        return self._lock

    async def restore(self, snapshot: SlamSnapshot | FixedSnapshot, home_id: str) -> None:
        async with self.transaction():
            await self._restore(snapshot, home_id)

    async def _restore(self, snapshot: SlamSnapshot | FixedSnapshot, home_id: str) -> None:
        from senior_mapping.references import SlamSnapshot

        binding = next(
            row for row in snapshot.waypoint_bindings if row.waypoint.waypoint_id == home_id
        )
        point = binding.waypoint
        await self.points.save_home(
            waypoint_id=home_id,
            pose=point.pose,
            map_ref=snapshot.map_ref
            if isinstance(snapshot, SlamSnapshot)
            else snapshot.watermark.map_ref,
            anchor_id=point.anchor_id,
            anchor_pose=binding.anchor_pose,
            source_robot_id=self.robot_id,
            status="needs_review",
            adopted=True,
            latitude=None,
            longitude=None,
            expected_revision=await self.points.home_revision(),
        )
        self._revision = await self.points.home_revision()
        self._capture_revision = self._revision

    async def edit(
        self,
        map_ref: MapRef,
        home_id: str,
        active: ActiveMap,
        source: object,
        poses: dict[str, Pose2D],
        pose: Pose2D,
        expected_revision: int,
    ) -> None:
        from senior_mapping.references import AnchoredWaypoint, WaypointBinding

        from vehicle_core.errors import DomainError, ErrorCode

        if await self.points.home_revision() != expected_revision:
            raise DomainError(ErrorCode.CONFLICT, "Home revision changed")
        current = await self.points.home()
        if current is None or current.waypoint.map_ref != map_ref:
            raise DomainError(ErrorCode.CONFLICT, "Home map changed")
        anchor = min(
            poses, key=lambda key: (poses[key].x - pose.x) ** 2 + (poses[key].y - pose.y) ** 2
        )
        await self.points.save_home(
            waypoint_id=home_id,
            pose=pose,
            map_ref=map_ref,
            anchor_id=anchor,
            anchor_pose=poses[anchor],
            source_robot_id=self.robot_id,
            status="confirmed",
            adopted=True,
            latitude=None,
            longitude=None,
            expected_revision=expected_revision,
        )
        active.update_waypoints(
            source,
            expected_sequence=active.observation_sequence,
            changes=(
                WaypointBinding(AnchoredWaypoint(home_id, pose, anchor, False), poses[anchor]),
            ),
        )
        self._revision = await self.points.home_revision()
        self._capture_revision = self._revision

    async def __call__(
        self,
        map_ref: MapRef,
        home_id: str,
        active: ActiveMap,
        source: object,
        poses: dict[str, Pose2D],
        *,
        before: bool,
    ) -> None:
        revision = await self.points.home_revision()
        current = await self.points.home()
        if before:
            self._capture_revision = revision
            if self._revision is not None and revision != self._revision and current is not None:
                point = current.waypoint
                if (
                    point.map_ref == map_ref
                    and point.anchor_id in poses
                    and point.status == "confirmed"
                ):
                    from senior_mapping.references import (
                        AnchoredWaypoint,
                        WaypointBinding,
                        rebase_pose,
                    )

                    active.update_waypoints(
                        source,
                        expected_sequence=active.observation_sequence,
                        changes=(
                            WaypointBinding(
                                AnchoredWaypoint(
                                    home_id,
                                    rebase_pose(
                                        point.pose, current.anchor_pose, poses[point.anchor_id]
                                    ),
                                    point.anchor_id,
                                    False,
                                ),
                                poses[point.anchor_id],
                            ),
                        ),
                    )
            return
        binding = next(
            row for row in active.waypoint_bindings(source) if row.waypoint.waypoint_id == home_id
        )
        bound_point = binding.waypoint
        if (
            current is not None
            and current.waypoint.id == home_id
            and current.waypoint.map_ref == map_ref
            and current.waypoint.pose == bound_point.pose
            and current.waypoint.anchor_id == bound_point.anchor_id
            and current.anchor_pose == binding.anchor_pose
            and current.waypoint.status == "confirmed"
        ):
            self._revision = revision
            self._capture_revision = revision
            return
        await self.points.save_home(
            waypoint_id=home_id,
            pose=bound_point.pose,
            map_ref=map_ref,
            anchor_id=bound_point.anchor_id,
            anchor_pose=binding.anchor_pose,
            source_robot_id=self.robot_id,
            status="confirmed",
            adopted=True,
            latitude=None,
            longitude=None,
            expected_revision=self._capture_revision,
        )
        self._revision = await self.points.home_revision()
        self._capture_revision = self._revision
