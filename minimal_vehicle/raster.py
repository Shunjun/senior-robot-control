"""Immutable occupancy raster versions and connection-local pinned reads."""

from bisect import bisect_left
from dataclasses import dataclass, field
from hashlib import sha256
from struct import Struct, pack
from typing import Literal
from uuid import uuid4

import numpy as np
from senior_contracts.errors import ErrorCode
from senior_contracts.mapping import MapRefPayload
from senior_contracts.workspace import (
    MapManifestData,
    MapManifestRequest,
    MapOrigin,
    RasterBatch,
    RasterRead,
)

TILE_SIZE = 32
CELL_VALUES = bytes(range(101)) + b"\xff"
_CELL_DISPLAY = Struct("<8sIQQIIdddd")


@dataclass(frozen=True)
class CellDisplay:
    graph_sequence: int
    revision: int
    geometry: "Geometry"
    cells: bytes


def decode_cell_display(payload: bytes) -> CellDisplay:
    """Decode only the private stable_cells_v1 byte channel, never OccupancyGrid."""
    if len(payload) < _CELL_DISPLAY.size:
        raise ValueError("truncated private cell display")
    magic, version, graph, revision, width, height, resolution, x, y, yaw = (
        _CELL_DISPLAY.unpack_from(payload)
    )
    cells = payload[_CELL_DISPLAY.size :]
    if (
        magic != b"MVCELLS\0"
        or version != 1
        or not graph
        or not revision
        or resolution != 0.03
        or not 0 < width <= 65536
        or not 0 < height <= 65536
        or width * height > 1_048_576
        or len(cells) != width * height
        or cells.translate(None, bytes(range(5)))
    ):
        raise ValueError("invalid private cell display")
    MapOrigin(x=x, y=y, yaw=yaw)
    return CellDisplay(graph, revision, Geometry(width, height, resolution, x, y, yaw), cells)


def cell_raster(display: CellDisplay, previous: "Raster | None" = None) -> "Raster":
    return Raster.build(display.geometry, display.cells, previous, version=2)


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
    version: Literal[1, 2] = 1
    _cells: bytes = field(default=b"", repr=False, compare=False)

    @classmethod
    def build(
        cls,
        geometry: Geometry,
        cells: bytes,
        previous: "Raster | None" = None,
        *,
        version: Literal[1, 2] = 1,
    ) -> "Raster":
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
        # //Compatible: keep the v1 hash byte-for-byte; new class semantics get their own domain.
        digest = sha256(header)
        if version == 2:
            digest.update(b"mv-five-state-v1\0")
        elif version != 1:
            raise ValueError("unsupported raster version")
        digest.update(cells)
        grid_id = digest.hexdigest()
        if previous is not None and previous.grid_id == grid_id:
            return previous
        values = np.frombuffer(cells, dtype=np.uint8).reshape(height, width)
        if (version == 2 and values.max() > 4) or (
            version == 1 and cells.translate(None, CELL_VALUES)
        ):
            raise ValueError("invalid occupancy grid cell")

        columns = (width + TILE_SIZE - 1) // TILE_SIZE
        count = columns * ((height + TILE_SIZE - 1) // TILE_SIZE)
        if (
            previous
            and previous.geometry == geometry
            and previous.version == version
            and previous._cells
        ):
            # The SDK delivers a whole row-major image. Compare native bytes before
            # copying any tiles, including partial right/bottom edges.
            old = np.frombuffer(previous._cells, dtype=np.uint8).reshape(values.shape)
            diff = values != old
            rows = np.flatnonzero(diff.any(axis=1))
            changed = np.logical_or.reduceat(diff[rows], np.arange(0, width, TILE_SIZE), axis=1)
            row, col = np.nonzero(changed)
            indices = np.unique((rows[row] // TILE_SIZE) * columns + col).tolist()
            tiles = list(previous.tiles)
            hashes = bytearray(previous.hashes)
        else:
            indices = range(count)
            tiles = [b""] * count
            hashes = bytearray(32 * count)
        for index in indices:
            row, column = divmod(index, columns)
            top, left = row * TILE_SIZE, column * TILE_SIZE
            tile = values[top : top + TILE_SIZE, left : left + TILE_SIZE].tobytes()
            tiles[index] = tile
            hashes[32 * index : 32 * (index + 1)] = sha256(tile).digest()
        return cls(geometry, grid_id, columns, tuple(tiles), bytes(hashes), version, cells)

    def cells_view(self) -> np.ndarray:
        """Read-only row-major view backed by the original immutable bytes."""
        return np.frombuffer(self._cells, dtype=np.uint8).reshape(
            self.geometry.height, self.geometry.width
        )

    def manifest(self, robot_id: str, ref: MapRefPayload) -> MapManifestData:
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
            raster_version=self.version,
        )


@dataclass(frozen=True)
class Baseline:
    grid_id: str
    geometry: Geometry
    version: int
    hashes: bytes


@dataclass(frozen=True)
class PinnedRaster:
    source: tuple[int, str]
    raster: Raster
    base_grid_id: str | None
    changed: list[int]


@dataclass(frozen=True)
class BinaryTiles:
    manifest: MapManifestData
    tiles: tuple[bytes, ...]
    indices: list[int]


RasterReply = tuple[MapManifestData | BinaryTiles | None, ErrorCode | None]


class RasterReads:
    """Pin a version until release, source removal, selection change or socket closure."""

    def __init__(self, epoch: int) -> None:
        self._epoch = epoch
        self._sequence = 0
        self._generation: str | None = None
        self._reads: dict[str, PinnedRaster] = {}
        self._bases: dict[int, Baseline] = {}

    def clear(self) -> None:
        self._reads.clear()
        self._bases.clear()

    def disconnect(self, controller: int) -> None:
        self._bases.pop(controller, None)
        self._reads = {
            key: read for key, read in self._reads.items() if read.source[0] != controller
        }

    def select(self, generation: str | None) -> None:
        if generation != self._generation:
            self.clear()
            self._generation = generation

    def read(
        self, request: MapManifestRequest, ref: MapRefPayload | None, live: Raster | None
    ) -> RasterReply:
        owner = request.raster_owner
        source = None
        if owner is not None:
            if owner.epoch != self._epoch or owner.sequence <= self._sequence:
                return None, ErrorCode.CONFLICT
            self._sequence = owner.sequence
            active = set(owner.active_controllers)
            self._bases = {k: v for k, v in self._bases.items() if k in active}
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

        cursor = request.payload.raster_read
        if cursor is None:
            return live.manifest(request.robot_id, ref), None
        if source is None:
            return None, ErrorCode.CONFLICT
        if not cursor.release:
            return self._batch(request.robot_id, ref, live, source, cursor)
        read_id = cursor.read_id
        pin = self._reads.get(read_id) if read_id else None
        if pin is None or pin.source != source or read_id is None:
            return None, ErrorCode.CONFLICT
        raster = pin.raster
        self._bases[source[0]] = Baseline(
            raster.grid_id, raster.geometry, raster.version, raster.hashes
        )
        del self._reads[read_id]
        return raster.manifest(request.robot_id, ref), None

    def _batch(
        self,
        robot: str,
        ref: MapRefPayload,
        live: Raster,
        source: tuple[int, str],
        cursor: RasterRead,
    ) -> RasterReply:
        read_id = cursor.read_id
        if read_id is None:
            base = self._bases.get(source[0])
            if (
                base is not None
                and base.grid_id == cursor.base_grid_id
                and base.geometry == live.geometry
                and base.version == live.version
            ):
                # Each digest is a fixed 32-byte record. Diff all intervening revisions.
                old = np.frombuffer(base.hashes, dtype="V32")
                new = np.frombuffer(live.hashes, dtype="V32")
                changed = np.flatnonzero(old != new).tolist()
                base_id = base.grid_id
            else:
                changed = list(range(len(live.tiles)))
                base_id = None
            read_id = uuid4().hex
            pin = PinnedRaster(source, live, base_id, changed)
            self._reads[read_id] = pin
        else:
            pin = self._reads.get(read_id)
            if pin is None or pin.source != source or pin.base_grid_id != cursor.base_grid_id:
                return None, ErrorCode.CONFLICT
        if cursor.offset >= len(pin.raster.tiles):
            return None, ErrorCode.VALIDATION
        manifest = pin.raster.manifest(robot, ref)
        manifest.raster_batch = RasterBatch(
            read_id=read_id,
            map_generation=self._generation,
            base_grid_id=pin.base_grid_id,
            offset=cursor.offset,
        )
        start = bisect_left(pin.changed, cursor.offset)
        return BinaryTiles(manifest, pin.raster.tiles, pin.changed[start:]), None
