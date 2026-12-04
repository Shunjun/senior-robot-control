"""Freeze integrated evidence with the original ActiveMap and consumer."""

import argparse
import subprocess
from dataclasses import fields, replace
from pathlib import Path

from free_evidence_oracle import REVISION
from geometry_tracker_oracle import fixture_from


def capture(root, trace, expected):
    fixture = fixture_from(root)
    from senior_mapping.active import ActiveMap
    from senior_mapping.evidence import OccupancyThresholds, SourceIdentity, VerifiedBasis
    from senior_mapping.fixed_evidence import FixedEvidenceConsumer
    from senior_mapping.references import AnchorPose, AnchorSnapshot, GridExtent
    from senior_mapping.shared_scan import Beam

    from vehicle_core.errors import DomainError
    from vehicle_core.values import MapRef, Pose2D

    for module in ("active", "store", "fixed_evidence"):
        path = f"ros2/src/senior_mapping/senior_mapping/{module}.py"
        if (root / path).read_bytes() != subprocess.check_output(
            ["git", "-C", str(root), "show", f"{REVISION}:{path}"]
        ):
            raise ValueError(f"oracle source differs from {REVISION}: {path}")

    r = 0.05
    origin = (0.0, -1.0)
    size = (120, 80)
    profile = replace(fixture.synthetic_profile(), profile_id="synthetic-admitted")
    identity = Pose2D(0, 0, 0)
    threshold = OccupancyThresholds(0.05, 3, 1, 3, 1, 0.1, 1, 1, 2, -1, -5, 5, 2, 0.5)

    def emit(*values):
        print(*values, file=trace)

    def result(*values):
        print(*values, file=expected)

    class Episode:
        def __init__(self, name):
            self.ref = MapRef("fixture", 1)
            self.active = ActiveMap(self.ref, "odom", r)
            self.source = object()
            self.now = 0
            self.consumer = FixedEvidenceConsumer(
                threshold,
                profile=profile,
                clock=lambda: self.now,
            )
            self.active.bind_verified_source(
                self.source, backend_boot="backend", source_epoch="source"
            )
            self.anchors = {}
            self.sequence = 0
            self.ids = {}
            self.generations = {}
            self.previous_stamp = None
            allocate = self.active.allocate_support_id

            def identify(source):
                support = allocate(source)
                self.ids[support] = f"s{len(self.ids) + 1}"
                return support

            self.active.allocate_support_id = identify
            emit("I", name, *origin, *size)
            result("I", name)
            emit("P", *(getattr(profile, field.name) for field in fields(profile)))
            self.graph("a", identity)

        def state(self, status, previous):
            cut = self.active.fixed_snapshot(self.source)
            raster = self.active._store._fixed_raster
            w = cut.watermark
            result(
                "C",
                status,
                w.fixed_revision,
                w.evidence_revision,
                int(cut.grid is not previous),
                *raster.extent,
                cut.grid.cells.hex(),
            )
            result("T", *(v for p in sorted(raster.last_dirty_tiles) for v in p))
            for support in sorted(cut.supports, key=lambda member: self.ids[member.support_id]):
                result(
                    "S",
                    self.ids[support.support_id],
                    support.anchor_id,
                    support.created_evidence_revision,
                    support.updated_evidence_revision,
                    support.first_key.sequence,
                    support.last_key.sequence,
                    len(support.local_cells),
                    len(support.local_endpoints),
                )
                result("L", *(v for cell in sorted(support.local_cells) for v in cell))
                for x, y in support.local_endpoints:
                    result("H", f"{x:.17e}", f"{y:.17e}")
            for tile in cut.free_tiles:
                result("F", tile.anchor_id, tile.tile_x, tile.tile_y, tile.active_mask.hex())
            result("A", *sorted(self.ids[s] for s in self.consumer.tracker.bound_support_ids))
            result("E")
            return cut

        def graph(self, anchor, pose, corrections=()):
            previous = self.active.fixed_snapshot(self.source) if self.sequence else None
            self.anchors.update(corrections)
            self.anchors[anchor] = pose
            self.sequence += 1
            snapshot = AnchorSnapshot(
                self.ref,
                "odom",
                tuple(AnchorPose(key, value, True) for key, value in self.anchors.items()),
                GridExtent(*size, *origin),
            )
            self.active.commit(self.source, self.sequence, anchor, snapshot, ())
            if previous is None:
                self.active.bind_fixed_context(
                    self.source,
                    source_identity=SourceIdentity.from_key(fixture.episode_frame(1).key),
                    host_boot_id="host",
                    acceptance_floor=None,
                    acceptance_floor_steady_ns=0,
                    accepting=lambda: True,
                    clock=lambda: self.now,
                    profiles=self.consumer.profiles(),
                )
            cut = self.active.fixed_snapshot(self.source)
            if (
                previous is not None
                and previous.watermark.reference_generation != cut.watermark.reference_generation
            ):
                self.consumer.reset()  # Same reference transition as NativeSession._apply.
            w = cut.watermark
            generation = self.generations.setdefault(
                w.reference_generation,
                f"g{len(self.generations) + 1}",
            )
            emit("G", self.sequence, generation, w.anchor_digest, len(self.anchors))
            for key, value in self.anchors.items():
                emit(key, value.x, value.y, value.yaw)
            self.state("graph", previous.grid if previous is not None else None)

        def frame(self, seq, *, use_profile=True, anchor="a", odom=identity, beams=None, **values):
            scan = fixture.episode_frame(seq, **values)
            if beams is not None:
                scan = replace(scan, beams=beams)
            self.consumer.profile = profile if use_profile else None
            cut = self.active.fixed_snapshot(self.source)
            w = cut.watermark
            basis = VerifiedBasis(
                anchor,
                self.anchors[anchor],
                odom,
                w.graph_sequence,
                w.anchor_digest,
                self.ref,
                w.reference_generation,
            )
            time = scan.capture.time
            self.now = time.sample_steady_ns
            key = scan.key
            emit(
                "Q",
                int(use_profile),
                w.fixed_revision,
                w.graph_sequence,
                anchor,
                odom.x,
                odom.y,
                odom.yaw,
                time.stamp_ns,
                time.sample_steady_ns,
                time.received_steady_ns,
                scan.valid_until_steady_ns,
                self.now,
                key.sequence,
                key.backend_boot,
                key.bridge_boot_id,
                key.capture_generation,
                key.clock_generation,
                key.source_epoch,
                key.raw_gid,
                key.bridge_gid,
                scan.host_boot_id,
                scan.geometry_id,
                len(scan.beams),
            )
            for beam in scan.beams:
                emit(
                    beam.index,
                    beam.kind,
                    *beam.origin_odom,
                    int(beam.endpoint_odom is not None),
                    *(beam.endpoint_odom or ()),
                )
            if self.previous_stamp is not None and time.stamp_ns <= self.previous_stamp:
                # NativeSession rejects the repeated mailbox capture before C2.
                return self.state("duplicate", cut.grid)
            self.active.accept_scan(self.source, scan, basis)
            self.previous_stamp = time.stamp_ns
            try:
                self.consumer.consume(self.active, self.source, scan, basis)
            except DomainError as error:
                if str(error) != "coverage_limit: fixed extent":
                    raise
                return self.state("limit", cut.grid)
            return self.state("applied", cut.grid)

    wall = Episode("stable_occluded_motion_and_partial_removal")
    for seq in range(2, 5):
        first = wall.frame(seq, wall=True)
    assert len(first.supports) == 2
    for seq in range(5, 8):
        cut = wall.frame(seq, beams=(Beam(0, (0, 0.025), None, "invalid"),))
        assert cut.supports == first.supports
    for seq in range(8, 11):
        wall.frame(seq, wall=True)
    for seq, offset in ((11, 0.2), (12, 0.4), (13, 0.6), (14, 0.8)):
        moved = wall.frame(seq, offset=offset, wall=True)
    assert len(moved.supports) == 1
    for seq in range(15, 20):
        renewed = wall.frame(seq, offset=0.8, wall=True)
    assert len(renewed.supports) == 2
    obj = min(renewed.supports, key=lambda s: s.local_endpoints[0][1])
    static = max(renewed.supports, key=lambda s: s.local_endpoints[0][1])
    wall.graph("b", identity)
    for seq in range(20, 34):
        cleared = wall.frame(seq, anchor="b", beams=(Beam(0, (0, 0.025), (6, 0.025), "hit"),))
    remaining = {support.support_id: support for support in cleared.supports}
    assert 0 < len(remaining[obj.support_id].local_cells) < len(obj.local_cells)
    assert remaining[static.support_id] == static

    free = Episode("unprofiled_free_and_graph_invalidation")
    for seq in range(2, 5):
        seeded = free.frame(seq)
    assert len(seeded.supports) == 1
    free.graph("b", identity)
    for seq in range(5, 17):
        before = free.frame(
            seq, anchor="b", use_profile=False, beams=(Beam(0, (0, 0.025), (2.5, 0.025), "hit"),)
        )
    assert before.free_tiles and before.supports == seeded.supports
    free.graph("c", identity, corrections=(("a", Pose2D(-1, 0, 0)),))
    invalidated = free.active.fixed_snapshot(free.source)
    assert sum(x.bit_count() for t in invalidated.free_tiles for x in t.active_mask) < sum(
        x.bit_count() for t in before.free_tiles for x in t.active_mask
    )
    free.graph("d", identity, corrections=(("a", identity),))
    assert free.active.fixed_snapshot(free.source).free_tiles == invalidated.free_tiles

    failed = Episode("duplicate_and_failed_extent")
    probe = (Beam(0, (0, 0.025), (2.5, 0.025), "hit"),)
    for seq in range(2, 14):
        previous = failed.frame(seq, use_profile=False, beams=probe)
    duplicate = failed.frame(13, use_profile=False, beams=probe)
    assert duplicate is previous
    side = Beam(0, (0, 0.525), (2.5, 0.525), "hit")
    too_far = Beam(1, (0, 2.025), (60.025, 60.025), "hit")
    rejected = failed.frame(14, use_profile=False, beams=(side, too_far))
    assert rejected.grid is previous.grid and rejected.free_tiles == previous.free_tiles
    failed.frame(15, use_profile=False, beams=probe)
    # If the rejected side ray leaked into the accumulator, this second
    # accepted side ray would meet the count and span at the distant stamp.
    failed.frame(25, use_profile=False, beams=(side,))
    after = failed.frame(26, use_profile=False, beams=(side,))
    assert after.free_tiles == previous.free_tiles


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("oracle_root", type=Path)
    parser.add_argument("trace", type=Path)
    parser.add_argument("expected", type=Path)
    args = parser.parse_args()
    with args.trace.open("w") as trace, args.expected.open("w") as expected:
        capture(args.oracle_root.resolve(), trace, expected)


if __name__ == "__main__":
    main()
