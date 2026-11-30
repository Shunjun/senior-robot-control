"""Concrete IPC workspace validation with an explicit optional exported-map read effect."""

from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING

from senior_contracts import navigation as _navigation_values
from senior_contracts import workspace as _workspace_values

from vehicle_core import map_messages as _messages
from vehicle_core.errors import DomainError
from vehicle_core.ipc import IpcError
from vehicle_core.ipc_models import IpcFailure
from vehicle_core.map_messages import (
    ManifestRequest,
    TileRequest,
    VersionedManifestReply,
    VersionedTileReply,
)
from vehicle_core.values import MapRef, Pose2D
from vehicle_core.workspace_limits import MAX_GRID_CELLS, TILE_SIZE
from vehicle_manager.agent.local_clients import MapReader
from vehicle_manager.agent.request_ports import WorkspacePorts
from vehicle_manager.agent.workspace import WorkspaceReader as _WorkspaceReader
from vehicle_manager.storage.domain_bindings import TaskStore, WaypointStore

if TYPE_CHECKING:
    from senior_mapping.workspace import WorkspaceGrid

_PAGE_SIZE = 32
# //Compatible: historical private imports forward to canonical DTOs.
_MapReply = _messages.VersionedActiveMapReply
_Manifest = _messages.VersionedManifestReply
_Tile = _messages.VersionedTileReply
_Origin = _workspace_values.MapOrigin
_WaypointCreate = _navigation_values.WaypointCreateBody


ExportedManifest = Callable[["WorkspaceGrid", ManifestRequest], VersionedManifestReply | IpcFailure]
ExportedTile = Callable[["WorkspaceGrid", TileRequest], VersionedTileReply | IpcFailure]


def _missing_manifest(grid: WorkspaceGrid, request: ManifestRequest) -> VersionedManifestReply:
    raise ValueError("workspace export requires an explicit read effect")


def _missing_tile(grid: WorkspaceGrid, request: TileRequest) -> VersionedTileReply:
    raise ValueError("workspace export requires an explicit read effect")


class WorkspaceReader(_WorkspaceReader):
    def __init__(
        self,
        robot_id: str,
        tasks: TaskStore,
        waypoints: WaypointStore,
        maps: MapReader,
        *,
        exported_grid: WorkspaceGrid | None = None,
        exported_manifest: ExportedManifest | None = None,
        exported_tile: ExportedTile | None = None,
    ) -> None:
        super().__init__(
            robot_id,
            tasks,
            waypoints,
            maps,
            exported_grid=exported_grid,
            ports=WorkspacePorts(
                MapRef,
                Pose2D,
                DomainError,
                IpcError,
                MAX_GRID_CELLS,
                TILE_SIZE,
                exported_manifest or _missing_manifest,
                exported_tile or _missing_tile,
            ),
        )
        # Preserve the generic read-only validation before checking the new effect seam.
        if exported_grid is not None and (exported_manifest is None or exported_tile is None):
            raise ValueError("workspace export requires an explicit read effect")
