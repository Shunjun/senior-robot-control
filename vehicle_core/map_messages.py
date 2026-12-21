"""Agent/map owner IPC messages. These are distinct from public workspace business data."""

from typing import Annotated, Literal

from pydantic import Field, SerializerFunctionWrapHandler, model_serializer
from senior_contracts.base import ShortText, StrictModel
from senior_contracts.json_types import serialized_object
from senior_contracts.mapping import MapRefPayload
from senior_contracts.workspace import MapOrigin, RasterPage, RasterRead, RasterReadOwner
from typing_extensions import NotRequired, TypedDict

from vehicle_core.ipc_models import IpcRequest, IpcSuccess
from vehicle_core.workspace_limits import MAX_GRID_SIDE, TILE_SIZE


class ActiveMapRequest(IpcRequest):
    type: Literal["map.active"] = "map.active"


class RasterRequest(IpcRequest):
    raster_owner: RasterReadOwner | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        # //Compatible: earlier adapters receive the original IPC payload.
        return {
            field: value
            for field, value in serialized_object(handler(self)).items()
            if value is not None
        }


class ManifestRequest(RasterRequest):
    type: Literal["map.manifest"] = "map.manifest"
    map_id: ShortText
    reference_revision: int = Field(ge=0)
    raster_capability: Literal[1] | None = None
    raster_read: RasterRead | None = None


class TileRequest(RasterRequest):
    type: Literal["map.tile"] = "map.tile"
    map_id: ShortText
    reference_revision: int = Field(ge=0)
    grid_id: ShortText
    tile_x: int = Field(ge=0)
    tile_y: int = Field(ge=0)
    read_id: ShortText | None = None


class ActiveMapData(StrictModel):
    map_ref: MapRefPayload
    grid_id: ShortText


class ManifestData(ActiveMapData):
    width: int = Field(gt=0, le=MAX_GRID_SIDE)
    height: int = Field(gt=0, le=MAX_GRID_SIDE)
    resolution: float = Field(gt=0)
    origin: MapOrigin
    tile_size: Literal[32]
    display_only: bool = False
    waypoint_writes: bool = False
    navigation_ready: bool = False
    raster_version: Literal[1, 2, 3] | None = None
    raster_page: RasterPage | None = None


class TileData(ActiveMapData):
    tile_x: int = Field(ge=0)
    tile_y: int = Field(ge=0)
    width: int = Field(gt=0, le=TILE_SIZE)
    height: int = Field(gt=0, le=TILE_SIZE)
    cells: list[Annotated[int, Field(ge=-1, le=100)]] = Field(max_length=TILE_SIZE**2)


class VersionedActiveMapReply(ActiveMapData, IpcSuccess):
    pass


class VersionedManifestReply(ManifestData, IpcSuccess):
    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        for name in ("display_only", "waypoint_writes", "navigation_ready"):
            if value.get(name) is False:
                value.pop(name, None)
        for name in ("raster_version", "raster_page"):
            if value.get(name) is None:
                value.pop(name, None)
        return value


class VersionedTileReply(TileData, IpcSuccess):
    pass


class CatalogRequest(IpcRequest):
    type: Literal["map.catalog"] = "map.catalog"


class MapStatusRequest(IpcRequest):
    type: Literal["map.status"] = "map.status"


class MapCreateRequest(IpcRequest):
    type: Literal["map.create"] = "map.create"
    operation_id: ShortText
    name: str
    expected_generation: int


class MapTargetRequest(IpcRequest):
    type: Literal["map.activate", "map.delete"]
    operation_id: ShortText
    map_id: ShortText
    reference_revision: int
    expected_generation: int


class MapCalibrationRequest(IpcRequest):
    type: Literal["map.calibrate"] = "map.calibrate"
    operation_id: ShortText
    map_id: ShortText
    reference_revision: int
    expected_generation: int
    x: float
    y: float
    yaw: float


class MapHomeRequest(IpcRequest):
    type: Literal["map.home"] = "map.home"
    operation_id: ShortText
    map_id: ShortText
    reference_revision: int
    expected_generation: int
    x: float
    y: float
    yaw: float
    expected_home_revision: int


class MapExportRequest(IpcRequest):
    type: Literal["map.export"] = "map.export"
    operation_id: ShortText
    map_id: ShortText
    reference_revision: int
    path: str


class MapImportRequest(IpcRequest):
    type: Literal["map.import"] = "map.import"
    operation_id: ShortText
    path: str


class MapClearRequest(IpcRequest):
    type: Literal["map.clear"] = "map.clear"
    operation_id: ShortText
    map_id: ShortText
    reference_revision: int


class MapOperationReply(IpcSuccess):
    operation_id: str | None = None


MapWriteRequest = (
    MapCreateRequest
    | MapTargetRequest
    | MapCalibrationRequest
    | MapHomeRequest
    | MapExportRequest
    | MapImportRequest
    | MapClearRequest
)


class _BackendStopWire(TypedDict):
    v: Literal[1]
    type: Literal["map.backend.stop"]
    boot_id: NotRequired[str | None]


class BackendStopRequest(IpcRequest):
    type: Literal["map.backend.stop"] = "map.backend.stop"
    boot_id: str | None = None

    @model_serializer
    def serialize(self) -> _BackendStopWire:
        # //Compatible: the original management handshake omitted boot_id entirely.
        value = _BackendStopWire(v=self.v, type=self.type)
        if "boot_id" in self.model_fields_set:
            value["boot_id"] = self.boot_id
        return value
