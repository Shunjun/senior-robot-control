"""Immutable occupancy raster versions and connection-local pinned reads."""

from base64 import b64encode
from dataclasses import dataclass
from hashlib import sha256
from struct import pack
from uuid import uuid4

from senior_contracts.errors import ErrorCode
from senior_contracts.mapping import MapRefPayload
from senior_contracts.workspace import (
    MapManifestData,
    MapManifestRequest,
    MapOrigin,
    MapTileData,
    MapTileRequest,
    RasterPage,
)

TILE_SIZE = 32
PAGE_SIZE = 128
CELL_VALUES = bytes(range(101)) + b"\xff"
RasterRequest = MapManifestRequest | MapTileRequest
RasterReply = tuple[MapManifestData | MapTileData | None, ErrorCode | None]


@dataclass(frozen=True)
class Geometry:
    width: int
    height: int
    resolution: float
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Raster:
    geometry: Geometry
    grid_id: str
    columns: int
    tiles: tuple[bytes, ...]
    hashes: bytes

    @classmethod
    def build(cls, geometry: Geometry, cells: bytes, previous: "Raster | None" = None) -> "Raster":
        """Cut ROS row-major int8 bytes into compact tiles, including edge tiles."""
        width, height = geometry.width, geometry.height
        if not (0 < width <= 65536 and 0 < height <= 65536 and len(cells) == width * height):
            raise ValueError("invalid occupancy grid dimensions")
        MapOrigin(x=geometry.x, y=geometry.y, yaw=geometry.yaw)
        if not 0 < geometry.resolution < float("inf"):
            raise ValueError("invalid occupancy grid resolution")
        header = pack(
            ">IIdddd", width, height, geometry.resolution, geometry.x, geometry.y, geometry.yaw
        )
        version = sha256(header)
        version.update(cells)
        grid_id = version.hexdigest()
        if previous is not None and previous.grid_id == grid_id:
            return previous
        # ROS uses -1 for unknown and 0..100 for occupancy probability.
        if cells.translate(None, CELL_VALUES):
            raise ValueError("invalid occupancy grid cell")
        tiles = []
        for top in range(0, height, TILE_SIZE):
            for left in range(0, width, TILE_SIZE):
                right = min(left + TILE_SIZE, width)
                bottom = min(top + TILE_SIZE, height)
                tiles.append(
                    b"".join(
                        cells[row * width + left : row * width + right]
                        for row in range(top, bottom)
                    )
                )
        hashes = b"".join(sha256(tile).digest() for tile in tiles)
        return cls(geometry, grid_id, (width + TILE_SIZE - 1) // TILE_SIZE, tuple(tiles), hashes)

    def manifest(
        self, robot_id: str, ref: MapRefPayload, page: RasterPage | None = None
    ) -> MapManifestData:
        geometry = self.geometry
        return MapManifestData(
            robot_id=robot_id,
            map_ref=ref,
            grid_id=self.grid_id,
            tile_size=TILE_SIZE,
            width=geometry.width,
            height=geometry.height,
            resolution=geometry.resolution,
            origin=MapOrigin(x=geometry.x, y=geometry.y, yaw=geometry.yaw),
            # //Compatible: advertise fixed reads on the initial manifest without attaching a page.
            raster_version=1,
            raster_page=page,
        )

    def tile(self, robot_id: str, request: MapTileRequest) -> MapTileData | None:
        payload = request.payload
        x, y = payload.tile_x, payload.tile_y
        width = min(TILE_SIZE, self.geometry.width - x * TILE_SIZE)
        height = min(TILE_SIZE, self.geometry.height - y * TILE_SIZE)
        if width <= 0 or height <= 0:
            return None
        cells = self.tiles[y * self.columns + x]
        return MapTileData(
            robot_id=robot_id,
            map_ref=payload.map_ref,
            grid_id=self.grid_id,
            tile_x=x,
            tile_y=y,
            width=width,
            height=height,
            cells=list(memoryview(cells).cast("b")),
        )


@dataclass(frozen=True)
class PinnedRaster:
    source: tuple[int, str]
    raster: Raster


class RasterReads:
    """Pin a version until release, source removal, selection change or socket closure."""

    def __init__(self, epoch: int) -> None:
        self._epoch = epoch
        self._sequence = 0
        self._generation: str | None = None
        self._reads: dict[str, PinnedRaster] = {}

    def clear(self) -> None:
        self._reads.clear()

    def disconnect(self, controller: int) -> None:
        self._reads = {
            key: read for key, read in self._reads.items() if read.source[0] != controller
        }

    def select(self, generation: str | None) -> None:
        if generation != self._generation:
            self.clear()
            self._generation = generation

    def read(
        self, request: RasterRequest, ref: MapRefPayload | None, live: Raster | None
    ) -> RasterReply:
        owner = request.raster_owner
        source = None
        if owner is not None:
            if owner.epoch != self._epoch or owner.sequence <= self._sequence:
                return None, ErrorCode.CONFLICT
            self._sequence = owner.sequence
            active = set(owner.active_controllers)
            self._reads = {
                key: read for key, read in self._reads.items() if read.source[0] in active
            }
            if owner.controller_generation not in active:
                return None, ErrorCode.CONFLICT
            source = (owner.controller_generation, request.session_id)
        payload = request.payload
        if ref is None:
            return None, ErrorCode.UNAVAILABLE
        if payload.map_ref != ref:
            return None, ErrorCode.CONFLICT
        if live is None:
            return None, ErrorCode.UNAVAILABLE

        if isinstance(request, MapTileRequest):
            # //Compatible: a tile without a read ID addresses the current grid.
            read_id = request.payload.read_id
            raster = live if read_id is None else self._pinned(read_id, source)
            if raster is None or request.payload.grid_id != raster.grid_id:
                return None, ErrorCode.CONFLICT
            tile = raster.tile(request.robot_id, request)
            return (tile, None) if tile is not None else (None, ErrorCode.VALIDATION)

        cursor = request.payload.raster_read
        if cursor is None:
            # //Compatible: the legacy manifest has no fixed read or hash page.
            return live.manifest(request.robot_id, ref), None
        if source is None:
            return None, ErrorCode.CONFLICT
        if cursor.read_id is None:
            read_id = next(
                (
                    key
                    for key, read in self._reads.items()
                    if read.source == source and read.raster is live
                ),
                None,
            )
            if read_id is None:
                read_id = uuid4().hex
                self._reads[read_id] = PinnedRaster(source, live)
            raster = live
        else:
            read_id = cursor.read_id
            raster = self._pinned(read_id, source)
            if raster is None:
                return None, ErrorCode.CONFLICT
        if cursor.release:
            del self._reads[read_id]
            return raster.manifest(request.robot_id, ref), None

        offset = cursor.offset
        if offset >= len(raster.tiles):
            return None, ErrorCode.VALIDATION
        end = min(offset + PAGE_SIZE, len(raster.tiles))
        page = RasterPage(
            read_id=read_id,
            map_generation=self._generation,
            offset=offset,
            hashes=b64encode(raster.hashes[offset * 32 : end * 32]).decode("ascii"),
            next_offset=end if end < len(raster.tiles) else None,
        )
        return raster.manifest(request.robot_id, ref, page), None

    def _pinned(self, read_id: str, source: tuple[int, str] | None) -> Raster | None:
        read = self._reads.get(read_id)
        return read.raster if read is not None and read.source == source else None
