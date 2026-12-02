"""Bounded map reads from an authoritative, immutable occupancy grid."""

import hashlib
import json
import math
from base64 import b64encode
from collections.abc import Callable, Iterable, Iterator, Mapping, Sequence
from dataclasses import asdict, dataclass
from functools import cached_property
from typing import Literal, TypeAlias, overload
from uuid import uuid4

from pydantic import TypeAdapter, ValidationError
from senior_contracts.json_types import JsonValue
from senior_contracts.mapping import MapRefPayload
from senior_contracts.workspace import MapOrigin, RasterPage, RasterReadOwner

from senior_mapping.evidence import (
    FIXED_PIXELS,
    FreeTile,
    OccupancySnapshot,
    StableSupport,
    fixed_pose,
    fixed_real,
    fixed_uint,
)
from senior_mapping.references import AnchorPose, GridExtent, LegacyBase
from vehicle_core.ipc import MAX_FRAME
from vehicle_core.ipc_models import IpcFailure
from vehicle_core.map_messages import (
    ActiveMapRequest,
    ManifestRequest,
    TileRequest,
    VersionedActiveMapReply,
    VersionedManifestReply,
    VersionedTileReply,
)
from vehicle_core.values import MapRef, Pose2D

# //Compatible: all map consumers share the same original limit values.
from vehicle_core.workspace_limits import MAX_GRID_CELLS as MAX_GRID_CELLS
from vehicle_core.workspace_limits import MAX_GRID_SIDE as MAX_GRID_SIDE
from vehicle_core.workspace_limits import TILE_SIZE as TILE_SIZE

_HASHES_PER_PAGE = 128
_HASH_BYTES = 32


@dataclass(frozen=True)
class WorkspaceGrid:
    """One map raster cut. Its id changes whenever its reference, geometry or cells change."""

    map_ref: MapRef
    grid_id: str
    width: int
    height: int
    resolution: float
    origin: Pose2D
    # Dense archives use bytes (255 encodes unknown) to bound memory use.
    cells: tuple[int, ...] | bytes
    display_only: bool = False
    waypoint_writes: bool = False

    def __post_init__(self) -> None:
        size = self.width * self.height
        if (
            not self.grid_id.strip()
            or len(self.grid_id) > 128
            or not 0 < self.width <= MAX_GRID_SIDE
            or not 0 < self.height <= MAX_GRID_SIDE
            or size > MAX_GRID_CELLS
            or len(self.cells) != size
            or not math.isfinite(self.resolution)
            or self.resolution <= 0
            or (
                any(cell > 100 and cell != 255 for cell in self.cells)
                if isinstance(self.cells, bytes)
                else any(type(cell) is not int or not -1 <= cell <= 100 for cell in self.cells)
            )
        ):
            raise ValueError("invalid occupancy grid")

    def tile_rows(self, tile_x: int, tile_y: int) -> Iterator[tuple[int, ...] | bytes]:
        x, y = tile_x * TILE_SIZE, tile_y * TILE_SIZE
        width = min(TILE_SIZE, self.width - x)
        for row in range(y, min(y + TILE_SIZE, self.height)):
            start = row * self.width + x
            yield self.cells[start : start + width]

    @cached_property
    def tile_hashes(self) -> tuple[bytes, ...]:
        hashes = []
        for y in range(0, self.height, TILE_SIZE):
            for x in range(0, self.width, TILE_SIZE):
                width = min(TILE_SIZE, self.width - x)
                height = min(TILE_SIZE, self.height - y)
                digest = hashlib.sha256(bytes((width, height)))
                for row in self.tile_rows(x // TILE_SIZE, y // TILE_SIZE):
                    payload = row if isinstance(row, bytes) else bytes(cell & 255 for cell in row)
                    digest.update(payload)
                hashes.append(digest.digest())
        return tuple(hashes)


# //Compatible: C3 absolute materialization uses the original public grid class.
AbsoluteGrid = WorkspaceGrid


def render_stable_grid(
    map_ref: MapRef,
    grid_id: str,
    extent: GridExtent,
    cell_size_m: float,
    occupancy: OccupancySnapshot,
) -> WorkspaceGrid:
    """Render confirmed occupancy only; absence never proves free space.

    Geometry is bounded before allocating the dense raster. This is a display
    projection, not a localization result or a navigation permission.
    """
    width, height = extent.width, extent.height
    if (
        type(width) is not int
        or type(height) is not int
        or not 0 < width <= MAX_GRID_SIDE
        or not 0 < height <= MAX_GRID_SIDE
        or width * height > MAX_GRID_CELLS
        or not math.isfinite(cell_size_m)
        or cell_size_m <= 0
    ):
        raise ValueError("invalid exported grid geometry")
    origin = Pose2D(extent.origin_x, extent.origin_y, 0.0)
    x0, y0 = math.floor(origin.x / cell_size_m), math.floor(origin.y / cell_size_m)
    pixels = bytearray(b"\xff") * (width * height)
    for evidence in occupancy.cells:
        x, y = evidence.cell[0] - x0, evidence.cell[1] - y0
        if 0 <= x < width and 0 <= y < height:
            pixels[y * width + x] = 100
    return WorkspaceGrid(
        map_ref, grid_id, width, height, cell_size_m, origin, bytes(pixels), display_only=True
    )


@dataclass(frozen=True)
class RasterCut:
    read_id: str
    grid: WorkspaceGrid


class WorkspaceMap:
    """Serve a trusted map cut. Never infer a reference from an untagged ROS topic."""

    def __init__(
        self,
        active_grid: Callable[[], WorkspaceGrid | None],
        generation: Callable[[], str | None] = lambda: None,
    ) -> None:
        self._active_grid = active_grid
        self._generation = generation
        self._scope: tuple[MapRef, str | None] | None = None
        self._epoch = 0
        self._sequence = 0
        self._cuts: dict[int, RasterCut] = {}

    def _current_grid(self) -> WorkspaceGrid | None:
        grid = self._active_grid()
        scope = None if grid is None else (grid.map_ref, self._generation())
        if scope != self._scope:
            self._cuts.clear()
            self._scope = scope
        return grid

    def _read_cut(
        self,
        owner: RasterReadOwner | None,
        grid: WorkspaceGrid,
        read_id: str | None,
        *,
        release: bool = False,
    ) -> RasterCut | None:
        if owner is None or owner.epoch < self._epoch:
            return None
        if owner.epoch > self._epoch:
            self._cuts.clear()
            self._epoch, self._sequence = owner.epoch, 0
        if (
            self._sequence < 0
            or owner.sequence <= self._sequence
            or owner.controller_generation not in owner.active_controllers
        ):
            return None
        self._sequence = owner.sequence
        active = set(owner.active_controllers)
        for retired in self._cuts.keys() - active:
            del self._cuts[retired]
        controller = owner.controller_generation
        if read_id is None:
            opened = RasterCut(uuid4().hex, grid)
            self._cuts[controller] = opened
            return opened
        cut = self._cuts.get(controller)
        if cut is None or cut.read_id != read_id:
            return None
        if release:
            del self._cuts[controller]
        return cut

    def retire_epoch(self, epoch: int) -> None:
        if epoch >= self._epoch:
            self._cuts.clear()
            self._epoch, self._sequence = epoch, -1

    def active(self, request: ActiveMapRequest) -> VersionedActiveMapReply | IpcFailure:
        return self._active()

    def _active(self) -> VersionedActiveMapReply | IpcFailure:
        grid = self._current_grid()
        if grid is None:
            return IpcFailure(v=1, error="unavailable")
        return VersionedActiveMapReply(
            v=1,
            map_ref=MapRefPayload(
                map_id=grid.map_ref.map_id, reference_revision=grid.map_ref.reference_revision
            ),
            grid_id=grid.grid_id,
        )

    def manifest(self, request: ManifestRequest) -> VersionedManifestReply | IpcFailure:
        return self._manifest(request)

    def _manifest(self, request: ManifestRequest) -> VersionedManifestReply | IpcFailure:
        grid = self._current_grid()
        if grid is None:
            return IpcFailure(v=1, error="unavailable")
        if (
            request.map_id != grid.map_ref.map_id
            or request.reference_revision != grid.map_ref.reference_revision
        ):
            return IpcFailure(v=1, error="conflict")
        cut = None
        read = request.raster_read
        if read is not None:
            cut = self._read_cut(request.raster_owner, grid, read.read_id, release=read.release)
            if cut is None:
                return IpcFailure(v=1, error="conflict")
            grid = cut.grid
        reply = VersionedManifestReply(
            v=1,
            map_ref=MapRefPayload(
                map_id=grid.map_ref.map_id, reference_revision=grid.map_ref.reference_revision
            ),
            grid_id=grid.grid_id,
            width=grid.width,
            height=grid.height,
            resolution=grid.resolution,
            origin=MapOrigin(x=grid.origin.x, y=grid.origin.y, yaw=grid.origin.yaw),
            tile_size=32,
            display_only=grid.display_only,
            waypoint_writes=grid.waypoint_writes,
            # //Compatible: IPC clients that do not probe retain the original manifest shape.
            raster_version=1 if request.raster_capability == 1 or read is not None else None,
        )
        if cut is not None and read is not None and not read.release:
            if not self._attach_hash_page(reply, cut, read.offset):
                return IpcFailure(v=1, error="validation")
        return reply

    def _attach_hash_page(
        self,
        reply: VersionedManifestReply,
        cut: RasterCut,
        offset: int,
    ) -> bool:
        hashes = cut.grid.tile_hashes
        if offset >= len(hashes):
            return False
        page = RasterPage(
            read_id=cut.read_id,
            map_generation=self._scope[1] if self._scope is not None else None,
            offset=offset,
            hashes="x",
            next_offset=max(len(hashes), 1000),  # Reserve at least the length of JSON null.
        )
        reply.raster_page = page
        # Use the IPC encoder's JSON representation, including escaped Unicode identity fields.
        overhead = (
            len(
                json.dumps(
                    reply.model_dump(mode="json"),
                    separators=(",", ":"),
                    allow_nan=False,
                ).encode()
            )
            - 1
        )
        capacity = (MAX_FRAME - overhead) // 4 * 3 // _HASH_BYTES
        if capacity <= 0:
            return False
        end = min(offset + min(capacity, _HASHES_PER_PAGE), len(hashes))
        page.hashes = b64encode(b"".join(hashes[offset:end])).decode("ascii")
        page.next_offset = end if end < len(hashes) else None
        return True

    def tile(self, request: TileRequest) -> VersionedTileReply | IpcFailure:
        return self._tile(request)

    def _tile(self, request: TileRequest) -> VersionedTileReply | IpcFailure:
        grid = self._current_grid()
        if grid is None:
            return IpcFailure(v=1, error="unavailable")
        if (
            request.map_id != grid.map_ref.map_id
            or request.reference_revision != grid.map_ref.reference_revision
        ):
            return IpcFailure(v=1, error="conflict")
        if request.read_id is not None:
            cut = self._read_cut(request.raster_owner, grid, request.read_id)
            if cut is None:
                return IpcFailure(v=1, error="conflict")
            grid = cut.grid
        # //Compatible: requests without a read ID still check the current raster.
        if request.grid_id != grid.grid_id:
            return IpcFailure(v=1, error="conflict")
        tx, ty = request.tile_x, request.tile_y
        if (
            type(tx) is not int
            or type(ty) is not int
            or not 0 <= tx < (grid.width + TILE_SIZE - 1) // TILE_SIZE
            or not 0 <= ty < (grid.height + TILE_SIZE - 1) // TILE_SIZE
        ):
            return IpcFailure(v=1, error="validation")
        x, y = tx * TILE_SIZE, ty * TILE_SIZE
        width, height = min(TILE_SIZE, grid.width - x), min(TILE_SIZE, grid.height - y)
        cells = [-1 if cell == 255 else cell for row in grid.tile_rows(tx, ty) for cell in row]
        return VersionedTileReply(
            v=1,
            map_ref=MapRefPayload(
                map_id=grid.map_ref.map_id, reference_revision=grid.map_ref.reference_revision
            ),
            grid_id=grid.grid_id,
            tile_x=tx,
            tile_y=ty,
            width=width,
            height=height,
            cells=cells,
        )

    def read(self, kind: str, fields: Mapping[str, JsonValue]) -> dict[str, object]:
        # //Compatible: old direct JSON readers keep their unversioned business result.
        # Production uses active/manifest/tile and always gets an explicit versioned DTO.
        grid = self._active_grid()
        if grid is None:
            return IpcFailure(v=1, error="unavailable").model_dump(exclude={"v"})
        if kind == "map.active":
            return self._active().model_dump(mode="json", exclude={"v"})
        if (
            fields.get("map_id") != grid.map_ref.map_id
            or type(fields.get("reference_revision")) is not int
            or fields.get("reference_revision") != grid.map_ref.reference_revision
        ):
            return IpcFailure(v=1, error="conflict").model_dump(exclude={"v"})
        if kind not in {"map.manifest", "map.tile"}:
            return IpcFailure(v=1, error="validation").model_dump(exclude={"v"})
        if kind == "map.tile" and fields.get("grid_id") != grid.grid_id:
            return IpcFailure(v=1, error="conflict").model_dump(exclude={"v"})
        model = ManifestRequest if kind == "map.manifest" else TileRequest
        raw = {
            key: value
            for key, value in fields.items()
            if key in model.model_fields
            and key not in {"raster_capability", "raster_read", "raster_owner", "read_id"}
        }
        try:
            request = TypeAdapter(ManifestRequest | TileRequest).validate_python(
                {**raw, "v": 1, "type": kind}
            )
        except ValidationError:
            return IpcFailure(v=1, error="validation").model_dump(exclude={"v"})
        reply = (
            self._manifest(request) if isinstance(request, ManifestRequest) else self._tile(request)
        )
        return reply.model_dump(mode="json", exclude={"v", "raster_version"})


# C3 projection and incremental cache. The authoritative members remain in store.


Cell: TypeAlias = tuple[int, int]
Point: TypeAlias = tuple[float, float]
Extent: TypeAlias = tuple[int, int, int, int]
TileKey: TypeAlias = tuple[str, float, int, int]
RasterKey: TypeAlias = (
    tuple[Literal["s"], str] | tuple[Literal["f"], TileKey] | tuple[Literal["l"], int]
)
LocalBit: TypeAlias = Cell | int


def fixed_grid_id(
    map_ref: MapRef, width: int, height: int, resolution: float, origin: Pose2D, cells: bytes
) -> str:
    geometry = dict(
        map_ref=asdict(map_ref),
        width=width,
        height=height,
        resolution_m=float(resolution),
        origin=[
            0.0 if origin.x == 0 else float(origin.x),
            0.0 if origin.y == 0 else float(origin.y),
            0.0,
        ],
    )
    return hashlib.sha256(
        json.dumps(
            geometry, sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False
        ).encode()
        + cells
    ).hexdigest()


def validate_absolute_grid(grid: WorkspaceGrid) -> None:
    for v in (grid.width, grid.height):
        fixed_uint(v)
    fixed_real(grid.resolution, positive=True)
    fixed_pose(grid.origin)
    if (
        not 0 < grid.width <= 65536
        or not 0 < grid.height <= 65536
        or grid.width * grid.height > FIXED_PIXELS
        or grid.origin.yaw != 0
        or type(grid.cells) is not bytes
        or len(grid.cells) != grid.width * grid.height
        or any(v not in (0, 100, 255) for v in grid.cells)
        or type(grid.display_only) is not bool
        or type(grid.waypoint_writes) is not bool
    ):
        raise ValueError("invalid absolute OFU grid")


def _transform(point: Point, pose: Pose2D) -> Point:
    x, y = point
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return pose.x + c * x - s * y, pose.y + s * x + c * y


def _inverse(point: Point, pose: Pose2D) -> Point:
    x, y = point[0] - pose.x, point[1] - pose.y
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return c * x + s * y, -s * x + c * y


def _quad(cell: Cell, r: float, pose: Pose2D) -> tuple[Point, ...]:
    x, y = cell[0] * r, cell[1] * r
    return tuple(_transform(p, pose) for p in ((x, y), (x + r, y), (x + r, y + r), (x, y + r)))


def _clip(poly: Sequence[Point], axis: int, edge: float, lower: bool) -> list[Point]:
    result: list[Point] = []
    if not poly:
        return result
    previous = poly[-1]
    before = previous[axis] >= edge if lower else previous[axis] <= edge
    for current in poly:
        inside = current[axis] >= edge if lower else current[axis] <= edge
        if inside != before:
            f = (edge - previous[axis]) / (current[axis] - previous[axis])
            result.append(
                (
                    previous[0] + f * (current[0] - previous[0]),
                    previous[1] + f * (current[1] - previous[1]),
                )
            )
        if inside:
            result.append(current)
        previous, before = current, inside
    return result


def _area_in(poly: Sequence[Point], x: float, y: float, r: float) -> float:
    for axis, edge, lower in ((0, x, True), (0, x + r, False), (1, y, True), (1, y + r, False)):
        poly = _clip(poly, axis, edge, lower)
    if not poly:
        return 0.0
    # Translate before shoelace to avoid large-world cancellation.
    p = [(a - x, b - y) for a, b in poly]
    return abs(sum(a[0] * b[1] - a[1] * b[0] for a, b in zip(p, p[1:] + p[:1], strict=False))) * 0.5


@dataclass(frozen=True)
class _Projection:
    occupied: frozenset[Cell] = frozenset()
    free: frozenset[Cell] = frozenset()
    # Broad-phase overlap retains partially covered free bits as well as rendered F.
    free_bits: tuple[tuple[Cell, LocalBit], ...] = ()


@dataclass
class RasterPatch:
    records: dict[RasterKey, _Projection | None]
    reverse: dict[Cell, set[RasterKey]]
    bit_reverse: dict[Cell, set[tuple[RasterKey, LocalBit]]]
    grid: WorkspaceGrid
    extent: Extent
    dirty_tiles: frozenset[Cell]


class FixedRaster:
    """Rebuildable sparse indices; stage only changed members and dirty cells.

    Immutable dense publication and SHA256 G necessarily read O(N) bytes when
    pixels/extent change. No member reprojection or old scan replay accompanies it.
    Evidence-only updates return the identical dense grid object.
    """

    def __init__(
        self,
        map_ref: MapRef,
        resolution: float,
        origin: Pose2D,
        width: int,
        height: int,
        display_only: bool,
        waypoint_writes: bool,
    ) -> None:
        self.map_ref, self.r = map_ref, resolution
        self.origin = origin  # persistent lattice origin; extent may grow negative
        self.extent = (0, 0, width, height)
        self.display_only, self.waypoint_writes = display_only, waypoint_writes
        self.records: dict[RasterKey, _Projection] = {}
        self.reverse: dict[Cell, set[RasterKey]] = {}
        self.bit_reverse: dict[Cell, set[tuple[RasterKey, LocalBit]]] = {}
        self._grid: WorkspaceGrid | None = None
        self.legacy: LegacyBase | None = None
        self.legacy_bound: dict[int, tuple[str, tuple[float, ...]]] = {}
        self.last_dirty_tiles: frozenset[Cell] = frozenset()

    def _cell(self, point: Point) -> Cell:
        # Quantize in a translation-invariant lattice. Subtracting an expanded
        # dense origin before division changed boundary endpoints by one ulp,
        # making a saved cut render differently after natural extent growth.
        def axis(value: float, origin: float) -> int:
            scaled_origin = origin / self.r
            integral = round(scaled_origin)
            fraction = scaled_origin - integral
            return math.floor(value / self.r - fraction) - integral

        return axis(point[0], self.origin.x), axis(point[1], self.origin.y)

    def _candidates(self, quad: Sequence[Point]) -> Iterator[tuple[Cell, float]]:
        lo = self._cell((min(p[0] for p in quad), min(p[1] for p in quad)))
        hi = self._cell((max(p[0] for p in quad), max(p[1] for p in quad)))
        if (hi[0] - lo[0] + 1) * (hi[1] - lo[1] + 1) > FIXED_PIXELS:
            raise ValueError("fixed_capacity: projected region")
        for y in range(lo[1], hi[1] + 1):
            for x in range(lo[0], hi[0] + 1):
                area = _area_in(
                    quad, self.origin.x + x * self.r, self.origin.y + y * self.r, self.r
                )
                if area > self.r * self.r * 1e-12:
                    yield (x, y), area

    def support_projection(self, support: StableSupport, pose: Pose2D) -> _Projection:
        cells: set[Cell] = set()
        for cell in support.local_cells:
            cells.update(c for c, area in self._candidates(_quad(cell, support.resolution_m, pose)))
        cells.update(self._cell(_transform(p, pose)) for p in support.local_endpoints)
        if len(cells) > FIXED_PIXELS:
            raise ValueError("fixed_capacity: occupied projection")
        return _Projection(occupied=frozenset(cells))

    def free_projection(self, tile: FreeTile, pose: Pose2D) -> _Projection:
        areas: dict[Cell, float] = {}
        bits: list[tuple[Cell, LocalBit]] = []
        for local in tile.cells():
            for cell, area in self._candidates(_quad(local, tile.resolution_m, pose)):
                areas[cell] = areas.get(cell, 0.0) + area
                bits.append((cell, local))
        # Area union is exact for disjoint local cells. Require the inverse target
        # corners inside the active cell union too; uncertain boundaries stay U.
        free = set()
        active = set(tile.cells())
        for cell, area in areas.items():
            if abs(area - self.r * self.r) > self.r * self.r * 1e-12:
                continue
            x, y = self.origin.x + cell[0] * self.r, self.origin.y + cell[1] * self.r
            points = ((x, y), (x + self.r, y), (x + self.r, y + self.r), (x, y + self.r))
            # Small inward samples avoid assigning a mathematically exact upper
            # edge to an adjacent half-open cell. No outward coverage is added.
            cx, cy = x + self.r * 0.5, y + self.r * 0.5
            if all(
                (math.floor(lx / tile.resolution_m), math.floor(ly / tile.resolution_m)) in active
                for lx, ly in (
                    _inverse((px + (cx - px) * 1e-12, py + (cy - py) * 1e-12), pose)
                    for px, py in points
                )
            ):
                free.add(cell)
        return _Projection(free=frozenset(free), free_bits=tuple(bits))

    def occupied_cells(self, updates: Mapping[RasterKey, _Projection | None]) -> set[Cell]:
        return (
            set[Cell]().union(*(p.occupied for p in updates.values() if p is not None))
            if updates
            else set()
        )

    @overload
    def overlapping_free(
        self,
        occupied: Iterable[Cell],
        updates: Mapping[RasterKey, _Projection | None],
        *,
        kind: Literal["f"] = "f",
    ) -> dict[TileKey, set[Cell]]: ...

    @overload
    def overlapping_free(
        self,
        occupied: Iterable[Cell],
        updates: Mapping[RasterKey, _Projection | None],
        *,
        kind: Literal["l"],
    ) -> dict[int, set[int]]: ...

    def overlapping_free(
        self,
        occupied: Iterable[Cell],
        updates: Mapping[RasterKey, _Projection | None],
        *,
        kind: Literal["f", "l"] = "f",
    ) -> dict[TileKey, set[Cell]] | dict[int, set[int]]:
        tiles: dict[TileKey, set[Cell]] = {}
        legacy: dict[int, set[int]] = {}
        changed = set(updates)
        for cell in occupied:
            for key, local in self.bit_reverse.get(cell, ()):
                if key[0] == kind and key not in changed:
                    if key[0] == "f":
                        if isinstance(local, int):
                            raise ValueError("free tile has a legacy bit index")
                        tiles.setdefault(key[1], set()).add(local)
                    elif key[0] == "l":
                        if not isinstance(local, int):
                            raise ValueError("legacy projection has a free tile coordinate")
                        legacy.setdefault(key[1], set()).add(local)
        for key, projection in updates.items():
            if key[0] == kind and projection is not None:
                for cell, local in projection.free_bits:
                    if cell in occupied:
                        if key[0] == "f":
                            if isinstance(local, int):
                                raise ValueError("free tile has a legacy bit index")
                            tiles.setdefault(key[1], set()).add(local)
                        elif key[0] == "l":
                            if not isinstance(local, int):
                                raise ValueError("legacy projection has a free tile coordinate")
                            legacy.setdefault(key[1], set()).add(local)
        return tiles if kind == "f" else legacy

    def install(
        self,
        anchors: Iterable[AnchorPose],
        supports: Iterable[StableSupport],
        tiles: Iterable[FreeTile],
        legacy: LegacyBase | None,
    ) -> None:
        poses: dict[str, Pose2D] = {}
        for anchor in anchors:
            if anchor.available:
                pose = anchor.pose
                if pose is None:
                    raise ValueError("available anchor has no pose")
                poses[anchor.anchor_id] = pose
        updates: dict[RasterKey, _Projection | None] = {
            ("s", s.support_id): self.support_projection(s, poses[s.anchor_id]) for s in supports
        }
        updates.update(
            {
                ("f", (t.anchor_id, t.resolution_m, t.tile_x, t.tile_y)): self.free_projection(
                    t, poses[t.anchor_id]
                )
                for t in tiles
            }
        )
        self.legacy = legacy
        if legacy is not None:
            for b in legacy.anchor_bindings:
                for index, quad in zip(b.base_cell_indices, b.local_quads, strict=False):
                    self.legacy_bound[index] = (b.anchor_id, quad)
            updates.update(self.legacy_projections(legacy, poses, self.legacy_bound))
        self.publish(self.prepare(updates))

    def legacy_projections(
        self, base: LegacyBase, poses: Mapping[str, Pose2D], indices: Iterable[int]
    ) -> dict[RasterKey, _Projection | None]:
        result: dict[RasterKey, _Projection | None] = {}
        for index in indices:
            key: RasterKey = ("l", index)
            if not base.live_mask[index // 8] & (1 << (index % 8)):
                result[key] = None
                continue
            covered = list(self.legacy_coverage(index, base, poses))
            value = base.grid.cells[index]
            result[key] = _Projection(
                occupied=frozenset(c for c, a in covered) if value == 100 else frozenset(),
                free=frozenset(
                    c for c, a in covered if abs(a - self.r * self.r) <= self.r * self.r * 1e-12
                )
                if value == 0
                else frozenset(),
                free_bits=tuple((c, index) for c, _area in covered) if value == 0 else (),
            )
        return result

    def legacy_coverage(
        self, index: int, base: LegacyBase, poses: Mapping[str, Pose2D] | None = None
    ) -> Iterator[tuple[Cell, float]]:
        """Positive-area target overlap for either bound or frozen base geometry."""
        if index in self.legacy_bound:
            anchor, quad = self.legacy_bound[index]
            if poses is None:
                raise TypeError("bound legacy geometry requires anchor poses")
            poly = tuple(_transform((quad[i], quad[i + 1]), poses[anchor]) for i in range(0, 8, 2))
        else:
            poly = _quad(
                (index % base.grid.width, index // base.grid.width), self.r, base.grid.origin
            )
        return self._candidates(poly)

    def legacy_indices(self, cell: Cell, legacy: LegacyBase) -> list[int]:
        # Frozen unbound base is axis aligned but need not share a lattice origin.
        x = self.origin.x + cell[0] * self.r
        y = self.origin.y + cell[1] * self.r
        g = legacy.grid
        x0, y0 = math.floor((x - g.origin.x) / self.r), math.floor((y - g.origin.y) / self.r)
        result = []
        for iy in range(y0, y0 + 2):
            for ix in range(x0, x0 + 2):
                if not 0 <= ix < g.width or not 0 <= iy < g.height:
                    continue
                bx, by = g.origin.x + ix * self.r, g.origin.y + iy * self.r
                if (
                    min(x + self.r, bx + self.r) - max(x, bx) > self.r * 1e-12
                    and min(y + self.r, by + self.r) - max(y, by) > self.r * 1e-12
                ):
                    result.append(iy * g.width + ix)
        return result

    def _legacy_value(self, cell: Cell, legacy: LegacyBase | None) -> int:
        if legacy is None:
            return 255
        g = legacy.grid
        x = self.origin.x + cell[0] * self.r
        y = self.origin.y + cell[1] * self.r
        area = 0.0
        for index in self.legacy_indices(cell, legacy):
            if index in self.legacy_bound or not legacy.live_mask[index // 8] & (1 << (index % 8)):
                continue
            value = g.cells[index]
            if value == 100:
                return 100
            if value == 0:
                bx = g.origin.x + (index % g.width) * self.r
                by = g.origin.y + (index // g.width) * self.r
                area += (min(x + self.r, bx + self.r) - max(x, bx)) * (
                    min(y + self.r, by + self.r) - max(y, by)
                )
        return 0 if abs(area - self.r * self.r) <= self.r * self.r * 1e-12 else 255

    def prepare(
        self,
        updates: dict[RasterKey, _Projection | None],
        *,
        extent: Extent | None = None,
        legacy: LegacyBase | None = None,
        legacy_dirty: Iterable[Cell] = (),
    ) -> RasterPatch:
        extent = self.extent if extent is None else extent
        x0, y0, x1, y1 = extent
        w, h = x1 - x0, y1 - y0
        if not 0 < w <= 65536 or not 0 < h <= 65536 or w * h > FIXED_PIXELS:
            raise ValueError("coverage_limit: fixed extent")
        reverse: dict[Cell, set[RasterKey]] = {}
        bit_reverse: dict[Cell, set[tuple[RasterKey, LocalBit]]] = {}
        dirty = set(legacy_dirty)
        for key, new in updates.items():
            old = self.records.get(key, _Projection())
            new_cells = frozenset() if new is None else new.occupied | new.free
            for cell in old.occupied | old.free | new_cells:
                if cell not in reverse:
                    reverse[cell] = set(self.reverse.get(cell, ()))
                reverse[cell].discard(key)
                if cell in new_cells:
                    reverse[cell].add(key)
                dirty.add(cell)
            for cell, local in old.free_bits:
                if cell not in bit_reverse:
                    bit_reverse[cell] = set(self.bit_reverse.get(cell, ()))
                bit_reverse[cell].discard((key, local))
                if key[0] == "l":
                    dirty.add(cell)
            if new is not None:
                for cell, local in new.free_bits:
                    if cell not in bit_reverse:
                        bit_reverse[cell] = set(self.bit_reverse.get(cell, ()))
                    bit_reverse[cell].add((key, local))
                    if key[0] == "l":
                        dirty.add(cell)
        old_grid = self._grid
        changed_extent = extent != self.extent or old_grid is None
        base = self.legacy if legacy is None else legacy
        if changed_extent:
            pixels = bytearray(b"\xff") * (w * h)
            if old_grid is not None:
                ox, oy, ox1, oy1 = self.extent
                for y in range(oy, oy1):
                    start = (y - y0) * w + (ox - x0)
                    pixels[start : start + old_grid.width] = old_grid.cells[
                        (y - oy) * old_grid.width : (y - oy + 1) * old_grid.width
                    ]
            else:
                # Initial restore may include a dense unbound legacy layer.
                for y in range(y0, y1):
                    for x in range(x0, x1):
                        pixels[(y - y0) * w + x - x0] = self._legacy_value((x, y), base)
        else:
            pixels = None
        changes: dict[int, int] = {}
        for cell in dirty:
            x, y = cell
            if not x0 <= x < x1 or not y0 <= y < y1:
                raise ValueError("fixed evidence falls outside accepted extent")
            value = self._legacy_value(cell, base)
            for key in reverse.get(cell, self.reverse.get(cell, ())):
                p = updates.get(key, self.records.get(key))
                if p is not None:
                    if cell in p.occupied:
                        value = 100
                        break
                    if cell in p.free and value != 100:
                        value = 0
            i = (y - y0) * w + x - x0
            if pixels is not None:
                current = pixels[i]
            else:
                if old_grid is None:
                    raise ValueError("fixed raster has no prior dense grid")
                current = old_grid.cells[i]
            if value != current:
                changes[i] = value
        if changes and pixels is None:
            if old_grid is None:
                raise ValueError("fixed raster has no prior dense grid")
            pixels = bytearray(old_grid.cells)
        if pixels is None:
            if old_grid is None:
                raise ValueError("fixed raster has no prior dense grid")
            grid = old_grid
        else:
            for i, v in changes.items():
                pixels[i] = v
            cells = bytes(pixels)
            origin = Pose2D(self.origin.x + x0 * self.r, self.origin.y + y0 * self.r, 0.0)
            identity = fixed_grid_id(self.map_ref, w, h, self.r, origin, cells)
            grid = WorkspaceGrid(
                self.map_ref,
                identity,
                w,
                h,
                self.r,
                origin,
                cells,
                self.display_only,
                self.waypoint_writes,
            )
        return RasterPatch(
            updates,
            reverse,
            bit_reverse,
            grid,
            extent,
            frozenset((x // 32, y // 32) for x, y in dirty),
        )

    def publish(self, patch: RasterPatch) -> None:
        for key, projection in patch.records.items():
            if projection is None:
                self.records.pop(key, None)
            else:
                self.records[key] = projection
        for cell, keys in patch.reverse.items():
            if keys:
                self.reverse[cell] = keys
            else:
                self.reverse.pop(cell, None)
        for cell, bits in patch.bit_reverse.items():
            if bits:
                self.bit_reverse[cell] = bits
            else:
                self.bit_reverse.pop(cell, None)
        self._grid, self.extent = patch.grid, patch.extent
        self.last_dirty_tiles = patch.dirty_tiles

    def grid(self) -> WorkspaceGrid | None:
        return self._grid
