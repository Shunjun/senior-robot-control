"""Fixed workspace read parameters and data, independent of store/ROS owners."""

from typing import Annotated, Literal

from pydantic import Field, SerializerFunctionWrapHandler, model_serializer, model_validator

from senior_contracts.base import ShortText, StrictModel
from senior_contracts.json_types import serialized_object
from senior_contracts.mapping import MapRefPayload
from senior_contracts.tasks import Schedule
from senior_contracts.transport import EnvelopeBase


class TaskGetPayload(StrictModel):
    map_ref: MapRefPayload
    task_id: ShortText


class WaypointListPayload(StrictModel):
    map_ref: MapRefPayload
    cursor: ShortText | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        if self.cursor is None:
            value.pop("cursor", None)
        return value


class RasterRead(StrictModel):
    read_id: ShortText | None = None
    offset: int = Field(default=0, ge=0)
    release: bool = False
    base_grid_id: ShortText | None = None

    @model_validator(mode="after")
    def check_cursor(self) -> "RasterRead":
        if self.release and self.base_grid_id is not None:
            raise ValueError("invalid binary raster cursor")
        continuation = self.offset > 0 or self.release
        if (continuation and self.read_id is None) or (self.release and self.offset > 0):
            raise ValueError("invalid raster read cursor")
        return self


class RasterReadOwner(StrictModel):
    """Relay-authenticated context, added after parsing the browser frame."""

    epoch: int = Field(ge=1)
    controller_generation: int = Field(ge=1)
    active_controllers: list[int]
    sequence: int = Field(ge=1)


class RasterPage(StrictModel):
    read_id: ShortText
    map_generation: ShortText | None
    offset: int = Field(ge=0)
    hashes: str = Field(min_length=1, max_length=5464)  # 128 SHA-256 digests, base64
    next_offset: int | None


class MapManifestPayload(StrictModel):
    map_ref: MapRefPayload
    raster_read: RasterRead | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        # //Compatible: omit extensions on legacy requests.
        if self.raster_read is None:
            value.pop("raster_read", None)
        return value


class MapTilePayload(StrictModel):
    map_ref: MapRefPayload
    grid_id: ShortText
    tile_x: int = Field(ge=0, le=2047)
    tile_y: int = Field(ge=0, le=2047)
    read_id: ShortText | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        # //Compatible: tile requests without a read ID still target the live raster.
        if self.read_id is None:
            value.pop("read_id", None)
        return value


class CatalogReadPayload(StrictModel):
    pass


class TaskGetRequest(EnvelopeBase):
    type: Literal["task.get"]
    payload: TaskGetPayload


class WaypointListRequest(EnvelopeBase):
    type: Literal["waypoint.list"]
    payload: WaypointListPayload


class RasterEnvelope(EnvelopeBase):
    raster_owner: RasterReadOwner | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        # //Compatible: unextended envelopes have no relay read context.
        if self.raster_owner is None:
            value.pop("raster_owner", None)
        return value


class MapManifestRequest(RasterEnvelope):
    type: Literal["map.manifest"]
    payload: MapManifestPayload


class MapTileRequest(RasterEnvelope):
    type: Literal["map.tile"]
    payload: MapTilePayload


class WorkspaceData(StrictModel):
    robot_id: ShortText
    map_ref: MapRefPayload
    grid_id: ShortText


class TaskGetData(WorkspaceData):
    task_id: ShortText
    name: str
    waypoint_ids: list[str]
    schedule: Schedule
    timezone: str
    enabled: bool
    revision: int
    created_at: str


class WaypointData(StrictModel):
    waypoint_id: ShortText
    x: float
    y: float
    yaw: float
    kind: str
    status: str


class WaypointListData(WorkspaceData):
    waypoints: list[WaypointData]
    next_cursor: str | None


class MapOrigin(StrictModel):
    x: float
    y: float
    yaw: float


class RasterBatch(StrictModel):
    read_id: ShortText
    map_generation: ShortText | None
    base_grid_id: ShortText | None
    offset: int = Field(ge=0)


class MapManifestData(WorkspaceData):
    raster_batch: RasterBatch | None = None
    width: int = Field(gt=0, le=65536)
    height: int = Field(gt=0, le=65536)
    resolution: float = Field(gt=0)
    origin: MapOrigin
    tile_size: Literal[32]
    display_only: bool = False
    waypoint_writes: bool = False
    navigation_ready: bool = False
    raster_version: Literal[1, 2, 3] | None = None
    raster_page: RasterPage | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        # //Compatible: WorkspaceReader projected these flags with exclude_defaults=True.
        for name in ("display_only", "waypoint_writes", "navigation_ready"):
            if value.get(name) is False:
                value.pop(name, None)
        for name in ("raster_version", "raster_page", "raster_batch"):
            if value.get(name) is None:
                value.pop(name, None)
        return value


class MapTileData(WorkspaceData):
    tile_x: int = Field(ge=0)
    tile_y: int = Field(ge=0)
    width: int = Field(gt=0, le=32)
    height: int = Field(gt=0, le=32)
    cells: list[Annotated[int, Field(ge=-1, le=100)]] = Field(max_length=1024)
