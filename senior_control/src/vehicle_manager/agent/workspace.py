"""Original management workspace reads and target checks; maps retain raster ownership."""

import math
from typing import TYPE_CHECKING, overload

if TYPE_CHECKING:
    from senior_mapping.workspace import WorkspaceGrid
from pydantic import ValidationError
from senior_contracts.errors import ErrorCode
from senior_contracts.mapping import MapCatalogData
from senior_contracts.navigation import WaypointCreateBody
from senior_contracts.tasks import ExpressionSchedule, IntervalSchedule
from senior_contracts.wire import (
    MapCatalogEnvelope,
    MapRefPayload,
    WorkspaceReadRequest,
)
from senior_contracts.workspace import (
    MapManifestData,
    MapManifestRequest,
    MapTileData,
    MapTileRequest,
    RasterRead,
    RasterReadOwner,
    TaskGetData,
    TaskGetRequest,
    WaypointData,
    WaypointListData,
    WaypointListRequest,
)

from vehicle_core.ipc_models import IpcFailure
from vehicle_core.map_messages import (
    ActiveMapRequest,
    CatalogRequest,
    ManifestRequest,
    TileRequest,
    VersionedManifestReply,
    VersionedTileReply,
)
from vehicle_core.values import MapRef, Pose2D
from vehicle_manager.agent.local_clients import MapReader
from vehicle_manager.agent.request_ports import WorkspacePorts
from vehicle_manager.storage.domain_bindings import StoredWaypoint, Waypoint
from vehicle_manager.tasks.models import TaskDefinition
from vehicle_manager.tasks.ports import MapReference, PoseReading
from vehicle_manager.tasks.store import TaskStore
from vehicle_manager.waypoints.store import WaypointStore

_PAGE_SIZE = 32


class WorkspaceReader:
    def __init__(
        self,
        robot_id: str,
        tasks: TaskStore,
        waypoints: WaypointStore[Waypoint, StoredWaypoint, Pose2D, MapRef],
        maps: MapReader,
        *,
        ports: WorkspacePorts,
        exported_grid: "WorkspaceGrid | None" = None,
    ) -> None:
        self._ports = ports
        self._robot_id = robot_id
        self._tasks = tasks
        self._waypoints = waypoints
        self._maps = maps
        if exported_grid is not None and not exported_grid.display_only:
            raise ValueError("workspace export must be read-only")
        self._exported_grid = exported_grid

    async def active_map(self) -> MapReference | None:
        try:
            reply = await self._maps.active(ActiveMapRequest(v=1))
            if isinstance(reply, IpcFailure):
                raise self._ports.ipc_error("active map unavailable")
            return self._ports.map_reference(reply.map_ref.map_id, reply.map_ref.reference_revision)
        except (self._ports.ipc_error, OSError, ValidationError):
            return self._exported_grid.map_ref if self._exported_grid is not None else None

    async def create_waypoint(self, body: WaypointCreateBody) -> None:
        pose = self._ports.pose(body.x, body.y, body.yaw)
        ref = MapRefPayload(map_id=body.map_id, reference_revision=body.reference_revision)
        manifest = await self._manifest(ref)
        if not manifest.waypoint_writes:
            raise self._ports.error(ErrorCode.UNAVAILABLE, "this map cannot create waypoints")
        await self._verify_target(ref, body.grid_id, pose, manifest)
        await self._waypoints.save_waypoint(
            waypoint_id=body.waypoint_id,
            pose=pose,
            map_ref=self._ports.map_reference(ref.map_id, ref.reference_revision),
            anchor_id="sim-world-origin",
            anchor_pose=self._ports.pose(0.0, 0.0, 0.0),
            source_robot_id=self._robot_id,
            status="confirmed",
            latitude=None,
            longitude=None,
            create_only=True,
        )

    async def verify_free_target(
        self, map_ref: MapReference, grid_id: str, pose: PoseReading
    ) -> None:
        ref = MapRefPayload(map_id=map_ref.map_id, reference_revision=map_ref.reference_revision)
        await self._verify_target(ref, grid_id, pose, await self._manifest(ref))

    async def verify_navigation_target(
        self, map_ref: MapReference, grid_id: str, pose: PoseReading
    ) -> None:
        ref = MapRefPayload(map_id=map_ref.map_id, reference_revision=map_ref.reference_revision)
        await self._verify_target(ref, grid_id, pose, await self._manifest(ref), allow_unknown=True)

    async def _verify_target(
        self,
        ref: MapRefPayload,
        grid_id: str,
        pose: PoseReading,
        manifest: VersionedManifestReply,
        *,
        allow_unknown: bool = False,
    ) -> None:
        if manifest.grid_id != grid_id:
            raise self._ports.error(ErrorCode.CONFLICT, "map changed before accepting the target")
        dx, dy = pose.x - manifest.origin.x, pose.y - manifest.origin.y
        c, s = math.cos(manifest.origin.yaw), math.sin(manifest.origin.yaw)
        gx = (c * dx + s * dy) / manifest.resolution
        gy = (-s * dx + c * dy) / manifest.resolution
        if not (0 <= gx < manifest.width and 0 <= gy < manifest.height):
            raise self._ports.error(ErrorCode.VALIDATION, "target is outside the map")
        column, row = math.floor(gx), math.floor(gy)
        tx, ix = divmod(column, self._ports.tile_size)
        ty, iy = divmod(row, self._ports.tile_size)
        tile = await self._tile(ref, grid_id=grid_id, tile_x=tx, tile_y=ty)
        if (
            (tile.grid_id, tile.tile_x, tile.tile_y) != (grid_id, tx, ty)
            or len(tile.cells) != tile.width * tile.height
            or not (ix < tile.width and iy < tile.height)
        ):
            raise self._ports.error(ErrorCode.CONFLICT, "target must be on current free space")
        cell = tile.cells[iy * tile.width + ix]
        if cell != 0 and not (allow_unknown and cell == -1):
            message = (
                "target must be on current free or unknown space"
                if allow_unknown
                else "target must be on current free space"
            )
            raise self._ports.error(ErrorCode.CONFLICT, message)
        await self._require_grid(ref, grid_id)

    async def verify_task_edit(self, task: TaskDefinition, grid_id: str) -> None:
        try:
            ref = MapRefPayload(
                map_id=task.map_ref.map_id, reference_revision=task.map_ref.reference_revision
            )
        except ValidationError as exc:
            raise self._ports.error(
                ErrorCode.VALIDATION, "invalid workspace map reference"
            ) from exc
        await self._require_grid(ref, grid_id)
        for waypoint_id in dict.fromkeys(task.waypoint_ids):
            point = await self._waypoints.waypoint(waypoint_id)
            if point is not None and point.waypoint.kind == "home":
                point = await self._waypoints.home()
                if point is not None and (not point.adopted or point.link_status != "confirmed"):
                    point = None
            if (
                point is None
                or point.waypoint.id != waypoint_id
                or point.waypoint.map_ref != task.map_ref
                or point.waypoint.status != "confirmed"
            ):
                raise self._ports.error(ErrorCode.CONFLICT, "task contains an unavailable waypoint")
        await self._require_grid(ref, grid_id)

    async def _require_grid(self, ref: MapRefPayload, grid_id: str) -> None:
        if (await self._manifest(ref)).grid_id != grid_id:
            raise self._ports.error(ErrorCode.CONFLICT, "map changed during task editing")

    @overload
    async def read(self, envelope: TaskGetRequest) -> TaskGetData: ...
    @overload
    async def read(self, envelope: WaypointListRequest) -> WaypointListData: ...
    @overload
    async def read(self, envelope: MapManifestRequest) -> MapManifestData: ...
    @overload
    async def read(self, envelope: MapTileRequest) -> MapTileData: ...
    @overload
    async def read(self, envelope: MapCatalogEnvelope) -> MapCatalogData: ...

    async def read(
        self, envelope: WorkspaceReadRequest | MapCatalogEnvelope
    ) -> TaskGetData | WaypointListData | MapManifestData | MapTileData | MapCatalogData:
        if envelope.robot_id != self._robot_id:
            raise self._ports.error(ErrorCode.VALIDATION, "workspace belongs to another robot")
        if isinstance(envelope, MapCatalogEnvelope):
            try:
                reply = await self._maps.catalog(CatalogRequest(v=1))
            except (self._ports.ipc_error, OSError, ValidationError) as exc:
                raise self._ports.error(ErrorCode.UNAVAILABLE, "map catalog unavailable") from exc
            if isinstance(reply, IpcFailure):
                raise self._ports.error(ErrorCode.UNAVAILABLE, "map catalog unavailable")
            if reply.robot_id != self._robot_id:
                raise self._ports.error(ErrorCode.CONFLICT, "catalog belongs to another robot")
            return MapCatalogData(
                robot_id=reply.robot_id,
                entries=reply.entries,
                selection=reply.selection,
                runtime_available=reply.runtime_available,
                phase=reply.phase,
            )
        ref = envelope.payload.map_ref
        if envelope.type == "map.tile":
            payload = envelope.payload
            owner = self._raster_owner(envelope) if payload.read_id is not None else None
            tile = await self._tile(
                ref,
                grid_id=payload.grid_id,
                tile_x=payload.tile_x,
                tile_y=payload.tile_y,
                allow_export=True,
                raster_owner=owner,
                read_id=payload.read_id,
            )
            if (tile.grid_id, tile.tile_x, tile.tile_y) != (
                payload.grid_id,
                payload.tile_x,
                payload.tile_y,
            ) or len(tile.cells) != tile.width * tile.height:
                raise self._ports.error(ErrorCode.CONFLICT, "map tile identity or size changed")
            return MapTileData(
                robot_id=self._robot_id,
                map_ref=ref,
                grid_id=tile.grid_id,
                tile_x=tile.tile_x,
                tile_y=tile.tile_y,
                width=tile.width,
                height=tile.height,
                cells=tile.cells,
            )
        if envelope.type == "map.manifest":
            read = envelope.payload.raster_read
            owner = self._raster_owner(envelope) if read is not None else None
            manifest = await self._manifest(
                ref, allow_export=True, raster_read=read, raster_owner=owner
            )
            return MapManifestData(
                robot_id=self._robot_id,
                map_ref=ref,
                grid_id=manifest.grid_id,
                width=manifest.width,
                height=manifest.height,
                resolution=manifest.resolution,
                origin=manifest.origin,
                tile_size=manifest.tile_size,
                display_only=manifest.display_only,
                waypoint_writes=manifest.waypoint_writes,
                navigation_ready=manifest.navigation_ready,
                raster_version=manifest.raster_version,
                raster_page=manifest.raster_page,
            )
        active = await self._manifest(ref)
        if envelope.type == "task.get":
            task = await self._tasks.get(envelope.payload.task_id)
            if task is None or task.map_ref != self._ports.map_reference(
                ref.map_id, ref.reference_revision
            ):
                raise self._ports.error(
                    ErrorCode.CONFLICT, "task is missing or belongs to another map"
                )
            if task.schedule.kind == "interval":
                assert task.schedule.every_seconds is not None
                schedule: IntervalSchedule | ExpressionSchedule = IntervalSchedule(
                    kind="interval", every_seconds=task.schedule.every_seconds
                )
            else:
                assert task.schedule.expression is not None
                schedule = ExpressionSchedule(kind="cron", expression=task.schedule.expression)
            result: TaskGetData | WaypointListData = TaskGetData(
                robot_id=self._robot_id,
                map_ref=ref,
                grid_id=active.grid_id,
                task_id=task.task_id,
                name=task.name or task.task_id,
                waypoint_ids=list(task.waypoint_ids),
                schedule=schedule,
                timezone=task.timezone,
                enabled=task.enabled,
                revision=task.revision,
                created_at=task.created_at.isoformat(),
            )
        else:
            records = await self._waypoints.page(
                self._ports.map_reference(ref.map_id, ref.reference_revision),
                envelope.payload.cursor or "",
                _PAGE_SIZE + 1,
            )
            points = [record.waypoint for record in records[:_PAGE_SIZE]]
            result = WaypointListData(
                robot_id=self._robot_id,
                map_ref=ref,
                grid_id=active.grid_id,
                waypoints=[
                    WaypointData(
                        waypoint_id=point.id,
                        x=point.pose.x,
                        y=point.pose.y,
                        yaw=point.pose.yaw,
                        kind=point.kind,
                        status=point.status,
                    )
                    for point in points
                ],
                next_cursor=points[-1].id if len(records) > _PAGE_SIZE else None,
            )
        if active.grid_id != (await self._manifest(ref)).grid_id:
            raise self._ports.error(ErrorCode.CONFLICT, "map changed during workspace read")
        return result

    def _raster_owner(self, envelope: MapManifestRequest | MapTileRequest) -> RasterReadOwner:
        owner = envelope.raster_owner
        if owner is None or owner.epoch != envelope.connection_epoch:
            raise self._ports.error(ErrorCode.CONFLICT, "map read has no current controller")
        return owner

    async def _manifest(
        self,
        ref: MapRefPayload,
        *,
        allow_export: bool = False,
        raster_read: RasterRead | None = None,
        raster_owner: RasterReadOwner | None = None,
    ) -> VersionedManifestReply:
        request = ManifestRequest(
            v=1,
            map_id=ref.map_id,
            reference_revision=ref.reference_revision,
            # //Compatible: an older adapter ignores the probe and returns its original DTO.
            raster_capability=1 if allow_export else None,
            raster_read=raster_read,
            raster_owner=raster_owner,
        )
        try:
            result = await self._maps.manifest(request)
        except (self._ports.ipc_error, OSError) as exc:
            if isinstance(exc, self._ports.ipc_error) and isinstance(
                exc.__cause__, ValidationError
            ):
                raise self._ports.error(
                    ErrorCode.UNAVAILABLE, "invalid map manifest reply"
                ) from exc.__cause__
            result = IpcFailure(v=1, error="unavailable")
        if (
            allow_export
            and raster_read is None
            and self._exported_grid is not None
            and isinstance(result, IpcFailure)
            and result.error in ("unknown_type", "unavailable")
        ):
            result = self._ports.exported_manifest(self._exported_grid, request)
        if isinstance(result, IpcFailure):
            self._map_failure(result)
        assert isinstance(result, VersionedManifestReply)
        if result.map_ref != ref:
            raise self._ports.error(ErrorCode.CONFLICT, "map reference changed")
        if result.width * result.height > self._ports.max_grid_cells:
            raise self._ports.error(ErrorCode.UNAVAILABLE, "map raster is too large")
        if result.display_only and not allow_export:
            raise self._ports.error(ErrorCode.UNAVAILABLE, "exported maps are read-only")
        return result

    async def _tile(
        self,
        ref: MapRefPayload,
        *,
        grid_id: str,
        tile_x: int,
        tile_y: int,
        allow_export: bool = False,
        read_id: str | None = None,
        raster_owner: RasterReadOwner | None = None,
    ) -> VersionedTileReply:
        request = TileRequest(
            v=1,
            map_id=ref.map_id,
            reference_revision=ref.reference_revision,
            grid_id=grid_id,
            tile_x=tile_x,
            tile_y=tile_y,
            read_id=read_id,
            raster_owner=raster_owner,
        )
        try:
            result = await self._maps.tile(request)
        except (self._ports.ipc_error, OSError) as exc:
            if isinstance(exc, self._ports.ipc_error) and isinstance(
                exc.__cause__, ValidationError
            ):
                raise self._ports.error(
                    ErrorCode.UNAVAILABLE, "invalid map tile reply"
                ) from exc.__cause__
            result = IpcFailure(v=1, error="unavailable")
        if (
            allow_export
            and read_id is None
            and self._exported_grid is not None
            and isinstance(result, IpcFailure)
            and result.error in ("unknown_type", "unavailable")
        ):
            result = self._ports.exported_tile(self._exported_grid, request)
        if isinstance(result, IpcFailure):
            self._map_failure(result)
        assert isinstance(result, VersionedTileReply)
        if result.map_ref != ref:
            raise self._ports.error(ErrorCode.CONFLICT, "map reference changed")
        return result

    def _map_failure(self, result: IpcFailure) -> None:
        if result.error in ("conflict", "validation"):
            raise self._ports.error(ErrorCode(result.error), "map reference or tile changed")
        raise self._ports.error(ErrorCode.UNAVAILABLE, "qualified map is unavailable")
