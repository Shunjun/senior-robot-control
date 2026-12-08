"""Generate and replay projection fixtures with the original FixedRaster."""

import argparse
import math
from pathlib import Path
from typing import TextIO

from free_evidence_oracle import load_oracle


def write_trace(stream: TextIO) -> None:
    def row(*values: object) -> None:
        print(*values, file=stream)

    def support(name, resolution, pose, endpoints, cells=None):
        if cells is None:
            cells = sorted(
                {(math.floor(x / resolution), math.floor(y / resolution)) for x, y in endpoints}
            )
        row(
            "S",
            name,
            resolution,
            *pose,
            len(cells),
            len(endpoints),
            *(axis for cell in cells for axis in cell),
            *(axis for point in endpoints for axis in point),
        )

    def free(name, resolution, pose, tile, offsets):
        mask = bytearray(128)
        for x, y in offsets:
            bit = y * 32 + x
            mask[bit // 8] |= 1 << (bit % 8)
        row("F", name, resolution, *pose, *tile, *(int(byte) for byte in mask))

    # The original test_fixed_three_state_lifecycle_episode checks that a
    # rotated free tile leaves a partially covered target cell unknown.
    row("L", 0.05, -0.013, 0.027)
    wall = [((x + 0.23) * 0.05, (y + 0.19) * 0.05) for x in range(-8, 6) for y in (-2, -1, 0)]
    support("wall", 0.05, (0.037, -0.081, 0.42), wall)
    row("A", "wall", -0.037, 0.082, -0.31)
    row("A", "wall", 0.037, -0.081, 0.42)
    free(
        "negative",
        0.05,
        (0.018, -0.029, 0.37),
        (-1, -1),
        [(x, y) for y in range(27, 32) for x in range(26, 32)],
    )
    row("A", "negative", -0.018, 0.029, -0.37)
    row("A", "negative", 0.018, -0.029, 0.37)
    free("empty", 0.05, (0, 0, 0), (-1, -1), [])
    free("signed_bits", 0.05, (0, 0, 0), (-1, -1), [(0, 0), (31, 0), (0, 31), (31, 31)])

    row("L", 0.5, 0, 0)
    # The last endpoint lives on a point-only boundary after rotation. The
    # interior points alone (including the summary) do not mark that target.
    support(
        "endpoint", 0.5, (0.5, 0.5, math.pi), [(0.1 + i * 0.001, 0.1) for i in range(40)] + [(0, 0)]
    )
    free("gap", 0.125, (0, 0, 0), (0, 0), [(x, y) for y in range(16) for x in range(16) if x != 7])
    free(
        "turned_gap",
        0.125,
        (0.1, -0.13, 0.22),
        (0, 0),
        [(x, y) for y in range(16) for x in range(16) if x != 7],
    )
    free("sliver", 0.5, (1e-8, 0, 0), (0, 0), [(0, 0), (1, 0)])
    # The area deficit is within tolerance, but an inward corner still lies
    # in the gap. The second target is fully covered by the same two bits.
    free("corner_veto", 0.5, (0.375e-12, 0, 0), (0, 0), [(0, 0), (1, 0)])
    row("X", 600)

    # The same retained members can be reprojected under different anchor poses.
    row("L", 0.5, 0, 0)
    free("floor", 0.5, (0, 0, 0), (0, 0), [(0, 0)])
    support("anchor_a", 0.5, (0, 0, 0), [(0.25, 0.25)])
    support("anchor_b", 0.5, (0, 0, 0), [(0.25, 0.25)])
    probes = (0, 0, 1, 0, 2, 0, -1, 0)
    row("C", -4, -4, 8, 8, *probes)
    row("A", "anchor_a", 0.5, 0, 0)
    row("C", -4, -4, 8, 8, *probes)
    row("A", "anchor_b", 1, 0, 0)
    row("C", -4, -4, 8, 8, *probes)
    row("A", "anchor_a", 0, 0, 0)
    row("A", "anchor_b", 0, 0, 0)
    row("C", -4, -4, 8, 8, *probes)

    # Grow a published extent while retaining its fractional lattice origin.
    row("L", 0.05, -0.013, 0.027)
    boundary = (-0.013 - 2 * 0.05, 0.027 + 3 * 0.05)
    around = tuple(
        value
        for exact in boundary
        for value in (math.nextafter(exact, -math.inf), exact, math.nextafter(exact, math.inf))
    )
    points = [coordinate for x in around[:3] for y in around[3:] for coordinate in (x, y)]
    support("anchored_edge", 0.05, (*boundary, 0), [(0, 0)])
    row("P", *points)
    row("C", -4, -4, 8, 8, 0, 0)
    row("C", -8, -6, 16, 17, 0, 0)
    row("P", *points)
    row("A", "anchored_edge", *boundary, 0)

    # Half ties in round(origin/resolution), translation and large-world clipping.
    for origin in (562949953421312.25, 562949953421311.75):
        row("L", 0.5, origin, -origin)
        row(
            "P",
            math.nextafter(origin, -math.inf),
            -origin,
            origin,
            -origin,
            math.nextafter(origin, math.inf),
            -origin,
        )
    row("L", 0.5, 100000.25, -100000.25)
    support("translated", 0.5, (100000.375, -100000.375, 0.27), [(0.25, 0.25), (-0.25, -0.25)])


def replay(stream: TextIO) -> None:
    from senior_mapping.evidence import FreeTile, SourceIdentity, StableSupport
    from senior_mapping.shared_scan import ScanKey
    from senior_mapping.workspace import FixedRaster

    from vehicle_core.values import MapRef, Pose2D

    scan = ScanKey("boot", "bridge", "epoch", 1, 1, "raw", "bridge_gid", 1, 1)
    source = SourceIdentity.from_key(scan)
    members = {}
    projections = {}
    raster = None

    def pairs(values, cast):
        return tuple((cast(x), cast(y)) for x, y in zip(values[::2], values[1::2], strict=True))

    def emit_cells(tag, cells):
        print(tag, len(cells), *(axis for cell in cells for axis in cell))

    def project(name, pose):
        tag, member = members[name]
        if tag == "S":
            result = raster.support_projection(member, pose)
            projections["s", name] = result
            emit_cells(tag, sorted(result.occupied))
        else:
            result = raster.free_projection(member, pose)
            projections["f", member.tile_key] = result
            emit_cells(tag, sorted(result.free))
            emit_cells("B", [(*target, *local) for target, local in result.free_bits])

    for line in stream:
        tag, *values = line.split()
        if tag == "L":
            resolution, x, y = map(float, values)
            raster = FixedRaster(
                MapRef("projection", 1), resolution, Pose2D(x, y, 0), 8, 8, False, False
            )
            members.clear()
            projections.clear()
        elif tag == "P":
            emit_cells(tag, [raster._cell(point) for point in pairs(values, float)])
        elif tag == "A":
            project(values[0], Pose2D(*map(float, values[1:])))
        elif tag == "C":
            extent = tuple(map(int, values[:4]))
            patch = raster.prepare(projections.copy(), extent=extent)
            raster.publish(patch)
            x0, y0, _, _ = extent
            print(
                tag,
                *(
                    patch.grid.cells[(y - y0) * patch.grid.width + x - x0]
                    for x, y in pairs(values[4:], int)
                ),
            )
        elif tag == "X":
            member = StableSupport(
                "oversize",
                "a",
                float(values[0]),
                (),
                (),
                ((0, 0),),
                None,
                None,
                None,
                "legacy-derived",
                None,
                None,
                1,
                1,
            )
            try:
                raster.support_projection(member, Pose2D(0, 0, 0))
            except ValueError as error:
                if str(error) != "fixed_capacity: projected region":
                    raise
            else:
                raise ValueError("oversized projection unexpectedly succeeded")
            print(tag, "projected_region")
        elif tag in ("S", "F"):
            name, resolution, px, py, yaw, *geometry = values
            resolution = float(resolution)
            pose = Pose2D(float(px), float(py), float(yaw))
            if tag == "S":
                count, endpoints = map(int, geometry[:2])
                cells = pairs(geometry[2 : 2 + count * 2], int)
                points = pairs(geometry[2 + count * 2 :], float)
                if len(points) != endpoints:
                    raise ValueError("unexpected endpoint count")
                member = StableSupport(
                    name,
                    name,
                    resolution,
                    points[:3],
                    points,
                    cells,
                    None,
                    None,
                    None,
                    "legacy-derived",
                    None,
                    None,
                    1,
                    1,
                )
            else:
                x, y, *mask = map(int, geometry)
                member = FreeTile(name, resolution, x, y, bytes(mask), 1, scan, source, 1)
            members[name] = tag, member
            project(name, pose)
        else:
            raise ValueError(f"unexpected projection trace tag {tag}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("oracle_root", type=Path)
    parser.add_argument("mode", choices=("generate", "replay"))
    parser.add_argument("trace", type=Path)
    args = parser.parse_args()
    load_oracle(args.oracle_root.resolve())
    if args.mode == "generate":
        with args.trace.open("w") as stream:
            write_trace(stream)
    else:
        with args.trace.open() as stream:
            replay(stream)


if __name__ == "__main__":
    main()
