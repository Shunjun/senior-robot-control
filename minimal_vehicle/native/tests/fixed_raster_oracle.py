"""Replay accepted fixture cuts through the original Python fixed store."""

import argparse
from collections import defaultdict
from copy import copy
from pathlib import Path
from typing import TextIO

from free_evidence_oracle import load_oracle


def write_trace(stream: TextIO) -> None:
    stream.write("""L 0.5 0 0 40 4
B 0
A a 0 0 0
A b 1 0 0
A c 2.5 0 0
A floor 0.125 0 0
A partial 0.125 1.625 0
E
B 1
S left a 0 2
S right b 0 2
S sweeper c 0 1
E
B 2
A b 0 0 0
E
B 3
R left
E
B 4
F floor 0 0 0 1 2 3
F floor 1 0 0 1 2
E
B 5
A c 0 -0.5 0
H -70000 0 40 4
E
B 5
A c 0 -0.5 0
E
B 6
R sweeper
E
B 5
F floor 0 0 0 1 2 3
E
B 7
F floor 0 0 0 1 2 3
E
B 8
F floor 1 0 0 1 2 3
E
B 9
F floor 1 0 0 1 2 3
E
B 10
A floor 0 1 0
E
B 11
A b -0.5 0 0
E
B 12
S right b 0 2 0 3
E
B 13
F partial 0 0 0
E
B 14
D partial 0 0
E
B 15
D floor 1 0
E
B 16
S cap a 2 2
F floor 0 0 0 1 2 3
E
B 17
R cap
E
""")


def batches(stream: TextIO):
    setup = next(stream).split()
    if setup[0] != "L":
        raise ValueError("missing lattice")
    yield setup[1:]
    for line in stream:
        tag, expected = line.split()
        if tag != "B":
            raise ValueError("missing batch")
        changes = []
        for row in stream:
            if row.strip() == "E":
                break
            changes.append(row.split())
        else:
            raise ValueError("missing batch end")
        yield int(expected), changes


def replay(stream: TextIO) -> None:
    from senior_mapping.evidence import (
        FixedDelta,
        FreeTile,
        ProfileProvenance,
        SourceIdentity,
        StableSupport,
        SupportRevocation,
        VerifiedBasis,
    )
    from senior_mapping.references import AnchorPose, AnchorSnapshot, GridExtent
    from senior_mapping.shared_scan import QualifiedScan, ScanKey
    from senior_mapping.store import MapReferenceStore, OccupancyIngestProgress
    from senior_perception.vision.raw_capture import RawCaptureHeader

    from vehicle_core.sample_time import SampleTime
    from vehicle_core.values import MapRef, Pose2D

    def scan_at(index):
        time = SampleTime(index, index, index, index, 1)
        header = RawCaptureHeader(
            time, "laser", "raw", "bridge_gid", "epoch", "bridge", 1, index, True, ""
        )
        key = ScanKey.of("backend", header)
        return QualifiedScan(key, header, "fixture", identity, (), index + 500_000_000, "host")

    def emit(label, revision, previous_grid):
        raster = store._fixed_raster
        grid = raster.grid()
        print(label, revision, int(grid is not previous_grid), *raster.extent, grid.cells.hex())
        print("T", *(axis for tile in sorted(raster.last_dirty_tiles) for axis in tile))
        for tile in sorted(store._fixed_tiles.values(), key=lambda item: item.tile_key):
            bits = [bit for bit in range(1024) if tile.active_mask[bit // 8] & (1 << (bit % 8))]
            print("F", tile.anchor_id, tile.tile_x, tile.tile_y, *bits)
        print("E")

    def graph(changes, number):
        staged = copy(store)
        staged._known_anchors = store._known_anchors | {
            name: Pose2D(*map(float, values)) for tag, name, *values in changes if tag == "A"
        }
        extent = initial
        for tag, *values in changes:
            if tag == "H":
                x0, y0, x1, y1 = map(int, values)
                extent = GridExtent(x1 - x0, y1 - y0, origin_x + x0 * r, origin_y + y0 * r)
        anchors = tuple(
            AnchorPose(name, pose, True) for name, pose in staged._known_anchors.items()
        )
        observation = AnchorSnapshot(ref, "odom", anchors, extent)
        stage = store._prepare_fixed_graph(staged, number, observation)
        store._publish_fixed_graph(stage)
        store._known_anchors = staged._known_anchors

    def evidence(changes, number):
        cut = store._fixed_cut
        scan = scan_at(number)
        key = scan.key
        edits, removals, tiles = [], [], []
        trigger = next((values[0] for tag, *values in changes if tag in ("F", "D")), "a")
        for tag, name, *values in changes:
            if tag == "S":
                anchor, *coords = values
                x = map(int, coords[::2])
                y = map(int, coords[1::2])
                cells = tuple(zip(x, y, strict=True))
                endpoints = tuple(((x + 0.5) * r, (y + 0.5) * r) for x, y in cells)
                prior = store._fixed_supports.get(name)
                if prior is None:
                    store._fixed_issued.add(name)
                edits.append(
                    StableSupport(
                        name,
                        anchor,
                        r,
                        endpoints[:32],
                        endpoints,
                        cells,
                        key if prior is None else prior.first_key,
                        key,
                        source,
                        "geometric",
                        profile.profile_id,
                        profile.evidence_digest,
                        number if prior is None else prior.created_evidence_revision,
                        number,
                    )
                )
            elif tag == "R":
                prior = store._fixed_supports[name]
                removals.append(
                    SupportRevocation(
                        name,
                        prior.updated_evidence_revision,
                        "motion_evidenced",
                        key,
                        trigger,
                    )
                )
            elif tag in ("F", "D"):
                tx, ty, *bits = map(int, values)
                mask = bytearray(128)
                for bit in bits:
                    mask[bit // 8] |= 1 << (bit % 8)
                prior = store._fixed_tiles.get((name, r, tx, ty))
                tiles.append(
                    FreeTile(
                        name,
                        r,
                        tx,
                        ty,
                        bytes(mask),
                        1 if prior is None else prior.tile_revision + 1,
                        key,
                        source,
                        number,
                    )
                )
        watermark = cut.watermark
        basis = VerifiedBasis(
            trigger,
            store._known_anchors[trigger],
            identity,
            watermark.graph_sequence,
            watermark.anchor_digest,
            ref,
            watermark.reference_generation,
        )
        store._fixed_accepted = scan, basis, None
        delta = FixedDelta(
            watermark, key, number, trigger, tuple(edits), tuple(removals), free_tiles=tuple(tiles)
        )
        candidate, supports, free_tiles, patch, charge = store._prepare_fixed_delta(
            cut, delta, None
        )
        store._fixed_capacity(candidate, supports, free_tiles, charge)
        store._publish_fixed(candidate, supports, free_tiles, patch)

    rows = iter(batches(stream))
    r, origin_x, origin_y, width, height = map(float, next(rows))
    identity = Pose2D(0, 0, 0)
    ref = MapRef("fixture", 1)
    store = MapReferenceStore(ref, "odom", r)
    initial = GridExtent(int(width), int(height), origin_x, origin_y)
    expected, changes = next(rows)
    if expected or any(tag != "A" for tag, *_ in changes):
        raise ValueError("initial batch must define fixture anchors")
    scan = scan_at(1)
    source = SourceIdentity.from_key(scan.key)
    # This profile is only metadata to satisfy the old evidence admission API.
    profile = ProfileProvenance("fixture", "a" * 64, {})
    binding = store.bind_ingest(ref, backend_boot="backend", source_epoch=source.source_epoch)
    store._ingest_progress = OccupancyIngestProgress(binding, 1, "a")
    store._grid = initial
    store._known_anchors = {name: Pose2D(*map(float, values)) for _, name, *values in changes}
    store._fixed_issued = set()
    store.bind_fixed_context(
        binding,
        source_identity=source,
        host_boot_id="host",
        acceptance_floor=None,
        acceptance_floor_steady_ns=0,
        accepting=lambda: True,
        clock=lambda: 0,
        profiles=(profile,),
    )
    revision = 1
    emit("OK", revision, None)
    for number, (expected, changes) in enumerate(rows, 2):
        previous = store._fixed_raster.grid()
        if expected != revision:
            emit("STALE", revision, previous)
            continue
        try:
            if any(tag == "A" for tag, *_ in changes):
                graph(changes, number)
            else:
                evidence(changes, number)
        except ValueError as error:
            if str(error) != "coverage_limit: fixed extent":
                raise
            emit("LIMIT", revision, previous)
        else:
            revision += 1
            emit("OK", revision, previous)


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
