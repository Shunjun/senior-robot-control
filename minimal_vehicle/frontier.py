"""On-demand geometry on an immutable five-state raster. Coordinates in cells locally."""

from dataclasses import dataclass
from functools import cached_property
from math import atan2, ceil, cos, floor, hypot, inf, isfinite, pi, sin, ulp

import numpy as np
from senior_contracts.snapshot import RobotPosePayload, VehicleDimensions

from minimal_vehicle.raster import Geometry, Raster


def half_extents(dimensions: VehicleDimensions) -> tuple[float, float]:
    if dimensions is None:
        raise ValueError("vehicle_dimensions_missing")
    return dimensions.length_m * 1.10 / 2, dimensions.width_m * 1.10 / 2


def local(g: Geometry, pose):
    dx, dy = pose.x - g.x, pose.y - g.y
    c, s = cos(g.yaw), sin(g.yaw)
    return (dx * c + dy * s) / g.resolution, (dy * c - dx * s) / g.resolution


def _roundoff(g: Geometry):
    # Allow for translation, rotation and scaling of world coordinates in cell units.
    return 4 * (ulp(float(max(g.width, g.height))) + (ulp(g.x) + ulp(g.y)) / g.resolution)


def contains(g: Geometry, pose):
    x, y = local(g, pose)
    # Translation alone can also put an exact edge a few ulps on its other side.
    eps = _roundoff(g)
    return -eps <= x < g.width - eps and -eps <= y < g.height - eps


def world(g: Geometry, x, y, yaw):
    c, s = cos(g.yaw), sin(g.yaw)
    return RobotPosePayload(
        x=g.x + (x * c - y * s) * g.resolution,
        y=g.y + (x * s + y * c) * g.resolution,
        yaw=atan2(sin(yaw + g.yaw), cos(yaw + g.yaw)),
    )


def distance(a, b):
    return hypot(a.x - b.x, a.y - b.y)


def _segment_clearance(x, y, u, v, cx, cy):
    """Euclidean distance from a segment to closed unit cells centred at cx, cy."""
    dx, dy = u - x, v - y

    # A closest point is either an endpoint, or a perpendicular projection
    # of a cell corner. Crossing the interior needs a separate intersection test.
    def endpoint_gap(a, b):
        return np.hypot(np.maximum(abs(cx - a) - 0.5, 0), np.maximum(abs(cy - b) - 0.5, 0))

    if not dx or not dy:
        # The segment itself is an axis-aligned (degenerate) rectangle.
        return np.hypot(
            np.maximum(abs(cx - (x + u) / 2) - (abs(dx) + 1) / 2, 0),
            np.maximum(abs(cy - (y + v) / 2) - (abs(dy) + 1) / 2, 0),
        ).min()

    cross = dx * (cy - y) - dy * (cx - x)
    normal_gap = abs(cross) - (abs(dx) + abs(dy)) / 2
    overlap = (abs(cx - (x + u) / 2) <= (abs(dx) + 1) / 2) & (
        abs(cy - (y + v) / 2) <= (abs(dy) + 1) / 2
    )
    if np.any(overlap & (normal_gap <= 0)):
        return 0.0

    # Only the support corner facing the line can project onto the interior.
    side = np.sign(cross)
    px = cx + side * np.sign(dy) * 0.5
    py = cy - side * np.sign(dx) * 0.5
    along = (px - x) * dx + (py - y) * dy
    interior = (along >= 0) & (along <= dx * dx + dy * dy) & (normal_gap > 0)
    perpendicular = normal_gap.min(where=interior, initial=inf) / hypot(dx, dy)
    return min(endpoint_gap(x, y).min(), endpoint_gap(u, v).min(), perpendicular)


@dataclass(order=True, frozen=True)
class Score:
    remaining_and_travel: float
    deviation: float
    negative_clearance: float

    @property
    def bottleneck(self):
        return -self.negative_clearance


class Frontier:
    def __init__(self, raster: Raster, dimensions):
        self.grid = raster.geometry
        if raster.version not in (2, 3):
            raise ValueError("frontier requires five-state cells")
        self.raster = raster
        self._blocked = None
        self.half_length, self.half_width = (
            v / self.grid.resolution for v in half_extents(dimensions)
        )
        self.roundoff = _roundoff(self.grid)

    @cached_property
    def cells(self):
        return self.raster.navigation_view()

    @property
    def blocked(self):
        if self._blocked is None:
            self._blocked = self.cells >= 3
        return self._blocked

    @cached_property
    def has_obstacles(self):
        return self.blocked.any()

    def fits(self, pose):
        """Separating axes of the body and the obstacle cells, including their area."""
        x, y = local(self.grid, pose)
        angle = pose.yaw - self.grid.yaw
        c, s = cos(angle), sin(angle)
        dx = abs(c) * self.half_length + abs(s) * self.half_width
        dy = abs(s) * self.half_length + abs(c) * self.half_width
        # Allow only round-off at a touching boundary.
        eps = self.roundoff
        if (
            x < dx - eps
            or y < dy - eps
            or x + dx > self.grid.width + eps
            or y + dy > self.grid.height + eps
        ):
            return False
        left, bottom = max(0, floor(x - dx + eps)), max(0, floor(y - dy + eps))
        region = np.s_[bottom : ceil(y + dy - eps), left : ceil(x + dx - eps)]
        # Arrival runs on the task loop. Decode only the footprint window
        # unless scoring has already materialized an obstruction map.
        blocked = self._blocked
        window = (
            blocked[region] if blocked is not None else self.raster.navigation_view(region) >= 3
        )
        rows, cols = np.nonzero(window)
        u, v = cols + 0.5 + left - x, rows + 0.5 + bottom - y
        radius = (abs(c) + abs(s)) / 2
        return not np.any(
            (np.abs(u * c + v * s) < self.half_length + radius - eps)
            & (np.abs(v * c - u * s) < self.half_width + radius - eps)
        )

    def _oblique_openings(self, cells, east):
        """Trace connected staircase edges, facing +x and +y in this rotated view."""
        tips = east[:-1, :-1] & (cells[1:, :-1] == 0)
        # A lone outside corner has no sloping tangent.
        if np.count_nonzero(tips) < 2:
            return
        visited = set()
        rows, cols = np.nonzero(tips)
        for row, col in zip(rows, cols, strict=True):
            if (row, col) in visited:
                continue
            x, y = col, row
            bends = []
            # Follow the top edge left to an inside corner, then the right
            # edge up to the next tip. Never bridge an obstacle or unknown gap.
            while True:
                i = x
                while i >= 0 and cells[y, i] in (1, 2) and cells[y + 1, i] == 0:
                    i -= 1
                if i < 0 or cells[y, i] not in (1, 2):
                    break
                j = y
                while j + 1 < len(cells) and east[j + 1, i]:
                    j += 1
                if j == y or j >= len(tips) or not tips[j, i]:
                    break
                bends.append((i + 1, y + 1))
                visited.add((j, i))
                x, y = i, j
            if not bends:
                continue

            # The chord between tips defines the tangent. Put the front face
            # against the innermost projected step; usable() checks both flanks.
            yaw = atan2(col - x, y - row)
            c, s = cos(yaw), sin(yaw)
            mx, my = (x + col) / 2 + 1, (y + row) / 2 + 1
            inset = max((mx - bx) * c + (my - by) * s for bx, by in bends) + self.half_length
            yield mx - inset * c, my - inset * s, yaw

    def _openings(self, cells, target_y):
        """Look along +x. Intersect the clear spans across the entire body depth."""
        free = (cells == 1) | (cells == 2)
        free[:, :-1] &= cells[:, 1:] == 0
        yield from self._oblique_openings(cells, free)
        depth = ceil(2 * self.half_length - self.roundoff)
        for edge in np.flatnonzero(free.any(axis=0)) + 1:
            if edge < depth:
                continue
            column = edge - self.half_length
            center = cells[:, floor(column)]
            possible = free[:, edge - 1] & ((center == 1) | (center == 2))
            if not possible.any():
                continue
            walls = (cells[:, edge - depth : edge] >= 3).any(axis=1)
            boundaries = np.flatnonzero(np.diff(np.r_[True, walls, True]))
            for low, high in boundaries.reshape(-1, 2):
                if high - low < 2 * self.half_width - self.roundoff:
                    continue
                # The span measures wall separation, not the length of the frontier.
                rows = np.flatnonzero(possible[low:high]) + low
                if not rows.size:
                    continue
                for run in np.split(rows, np.flatnonzero(np.diff(rows) > 1) + 1):
                    # Prefer cell centres within the run. Keep sub-cell offsets when
                    # the vehicle just fits between two walls.
                    lo = max(low + self.half_width, run[0])
                    hi = min(high - self.half_width, run[-1] + 1)
                    if lo > hi + self.roundoff:
                        continue
                    for ideal in (target_y, (low + high) / 2):
                        row = min(max(ideal, run[0] + 0.5), run[-1] + 0.5)
                        yield column, min(max(row, lo), hi), 0.0

    def candidates(self, start, final):
        g = self.grid
        tx, ty = local(g, final)
        # Rotate views, never the raster bytes. Every side faces increasing column.
        transforms = (
            (ty, lambda x, y: (x, y)),
            (g.width - tx, lambda x, y: (g.width - y, x)),
            (g.height - ty, lambda x, y: (g.width - x, g.height - y)),
            (tx, lambda x, y: (y, g.height - x)),
        )
        choices = []
        bearing = atan2(final.y - start.y, final.x - start.x)
        for k, (lateral, original) in enumerate(transforms):
            for x, y, yaw in self._openings(np.rot90(self.cells, k), lateral):
                p = world(g, *original(x, y), k * pi / 2 + yaw)
                if self.usable(p):
                    along = x * cos(yaw) + y * sin(yaw)
                    across = y * cos(yaw) - x * sin(yaw)
                    choices.append(
                        (p, floor(along / self.half_length), floor(across / self.half_width))
                    )

        def priority(item):
            p = item[0]
            return distance(p, final), -cos(p.yaw - bearing), distance(start, p)

        # Neighbouring steps of a jagged opening can describe the same body position.
        distinct = []
        buckets = {}
        for p, i, j in sorted(choices, key=priority):
            neighbours = (
                old
                for a in range(i - 1, i + 2)
                for b in range(j - 1, j + 2)
                for old in buckets.get((p.yaw, a, b), ())
            )
            if not any(self.same_opening(p, old) for old in neighbours):
                buckets.setdefault((p.yaw, i, j), []).append(p)
                distinct.append(p)
        return distinct

    def usable(self, pose):
        if not contains(self.grid, pose):
            return False
        x, y = local(self.grid, pose)
        return self.cells[max(0, floor(y)), max(0, floor(x))] in (1, 2) and self.fits(pose)

    def same_opening(self, p, old):
        """Group a centre within a previous footprint facing the same opening."""
        dx, dy = p.x - old.x, p.y - old.y
        c, s = cos(old.yaw), sin(old.yaw)
        return (
            p.yaw == old.yaw
            and abs(dx * c + dy * s) < self.half_length * self.grid.resolution
            and abs(dy * c - dx * s) < self.half_width * self.grid.resolution
        )

    def _bottleneck(self, path):
        """Smallest Euclidean distance to an occupied cell anywhere on the polyline, in metres.

        Map edges are frontiers, not walls. Only measure distance to obstacle
        cells. Once a gap is known, only closer cells can tighten it.
        """
        if not self.has_obstacles:
            return inf
        x, y = local(self.grid, path[0])
        # Find an upper bound near the start without listing the whole map's walls.
        best = max(1.0, self.half_width)
        while best < max(abs(x), abs(y), abs(x - self.grid.width), abs(y - self.grid.height)):
            window = self.blocked[
                max(0, floor(y - best)) : ceil(y + best), max(0, floor(x - best)) : ceil(x + best)
            ]
            if window.any():
                break
            best *= 2
        # Convert the square search window to an upper bound on Euclidean distance.
        best = hypot(best, best)
        for pose in path:
            u, v = local(self.grid, pose)
            left, right = sorted((x, u))
            bottom, top = sorted((y, v))
            x0, y0 = max(0, floor(left - best)), max(0, floor(bottom - best))
            rows, cols = np.nonzero(self.blocked[y0 : ceil(top + best), x0 : ceil(right + best)])
            if rows.size:
                cx, cy = cols + x0 + 0.5, rows + y0 + 0.5
                best = min(best, _segment_clearance(x, y, u, v, cx, cy))
                if best <= 0:
                    return 0.0
            x, y = u, v
        return best * self.grid.resolution

    def _swept_fits(self, path):
        radius = hypot(self.half_length, self.half_width)
        for a, b in zip(path[:-1], path[1:], strict=True):
            angle = atan2(sin(b.yaw - a.yaw), cos(b.yaw - a.yaw))
            travel = distance(a, b) / self.grid.resolution + abs(angle) * radius
            steps = max(1, ceil(2 * travel))
            for i in range(steps):
                t = i / steps
                if not self.fits(
                    RobotPosePayload(
                        x=a.x + (b.x - a.x) * t,
                        y=a.y + (b.y - a.y) * t,
                        yaw=a.yaw + angle * t,
                    )
                ):
                    return False
        return True

    def score(self, path, proposal, final, tolerance):
        """Compare metres travelled plus metres remaining. Break ties by fit and clearance."""
        if not isfinite(tolerance) or tolerance < 0:
            raise ValueError("invalid planner tolerance")
        if not path or not all(isfinite(p.x) and isfinite(p.y) and isfinite(p.yaw) for p in path):
            return None
        end = path[-1]
        deviation = distance(end, proposal)
        if deviation > tolerance or not self.usable(end):
            return None
        length = sum(distance(a, b) for a, b in zip(path[:-1], path[1:], strict=True))
        clearance = self._bottleneck(path)
        # Every orientation contains this disc. Nav2 still checks the full footprint.
        radius = min(self.half_length, self.half_width) - self.roundoff
        if clearance == 0 or clearance < radius * self.grid.resolution:
            return None
        if self.raster.version == 3 and self.has_obstacles and not self._swept_fits(path):
            return None
        return Score(length + distance(end, final), deviation, -clearance)
