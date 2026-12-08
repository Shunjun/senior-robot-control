"""Freeze the four original GeometryTracker tests with unmodified Python logic."""

import argparse
import importlib.util
import subprocess
from dataclasses import fields
from pathlib import Path
from typing import TextIO

from free_evidence_oracle import REVISION, load_oracle

TESTS = (
    "test_motion_revokes_bound_support_and_requires_new_stability_window",
    "test_capacity_never_truncates_current_hits",
    "test_short_displacement_then_stop_revokes_before_restability",
    "test_slow_cumulative_displacement_keeps_original_binding_baseline",
)


def fixture_from(root: Path):
    load_oracle(root)
    from senior_mapping import scan_geometry

    fixture = root / "ros2/src/senior_mapping/test/test_scan_geometry.py"
    for path in (fixture, Path(scan_geometry.__file__)):
        committed = subprocess.check_output(
            ["git", "-C", str(root), "show", f"{REVISION}:{path.relative_to(root)}"]
        )
        if path.read_bytes() != committed:
            raise ValueError(f"geometry oracle differs from {REVISION}: {path}")
    spec = importlib.util.spec_from_file_location("original_scan_geometry_tests", fixture)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def capture(root: Path, trace: TextIO, expected: TextIO) -> None:
    fixture = fixture_from(root)
    reference = fixture.GeometryTracker

    def record(*values):
        print(*values, file=trace)

    def result(*values):
        print(*values, file=expected)

    def key_fields(key):
        return (
            key.sequence,
            key.stamp_ns,
            key.backend_boot,
            key.bridge_boot_id,
            key.capture_generation,
            key.clock_generation,
            key.source_epoch,
            key.raw_gid,
            key.bridge_gid,
        )

    class Recorder(reference):
        def __init__(self, *, limits, clock_ns):
            super().__init__(limits=limits, clock_ns=clock_ns)
            record("I", case, *(getattr(limits, field.name) for field in fields(limits)))
            result("I", case)
            self.fixture_profile = fixture.synthetic_profile()
            record(
                "P",
                *(
                    getattr(self.fixture_profile, field.name)
                    for field in fields(self.fixture_profile)
                ),
            )
            self.updating = False

        def record_bindings(self):
            result("A", *sorted(self.bound_support_ids))

        def reset(self):
            super().reset()
            if not self.updating:
                record("R")
                result("R")
                self.record_bindings()

        def bind_support(self, local_track_id, support_ids):
            record("B", local_track_id, len(support_ids), *support_ids)
            try:
                super().bind_support(local_track_id, support_ids)
            except ValueError as error:
                result("B", local_track_id, str(error))
                self.record_bindings()
                raise
            result("B", local_track_id, "applied")
            self.record_bindings()

        def update(self, scan, *, profile):
            if profile is not None and profile != self.fixture_profile:
                raise ValueError("unexpected fixture profile")
            now = self._clock_ns()
            sample = scan.capture.time
            record(
                "F",
                int(profile is not None),
                now,
                sample.sample_steady_ns,
                sample.received_steady_ns,
                scan.valid_until_steady_ns,
                scan.host_boot_id,
                scan.geometry_id,
                *key_fields(scan.key),
                len(scan.beams),
            )
            for beam in scan.beams:
                record(
                    beam.index,
                    beam.kind,
                    *beam.origin_odom,
                    int(beam.endpoint_odom is not None),
                    *(beam.endpoint_odom or ()),
                )
            self.updating = True
            try:
                evidence = super().update(scan, profile=profile)
            finally:
                self.updating = False
            result(
                "E",
                evidence.evidence_revision,
                evidence.unresolved_reason or "ready",
                *key_fields(evidence.key),
                len(evidence.stable),
            )
            for contour in evidence.stable:
                result(
                    "S",
                    contour.local_track_id,
                    f"{contour.common_fraction:.12f}",
                    f"{contour.max_residual_m:.12f}",
                    *key_fields(contour.first_key),
                    *key_fields(contour.last_key),
                    len(contour.odom_surface),
                    len(contour.support_ids),
                    *contour.support_ids,
                )
                for index, (x, y) in zip(contour.beam_indices, contour.odom_surface, strict=True):
                    result("H", index, f"{x:.17e}", f"{y:.17e}")
            result("M", *evidence.moved_support_ids)
            self.record_bindings()
            return evidence

    fixture.GeometryTracker = Recorder
    for case in TESTS:
        getattr(fixture, case)()  # Run the original assertions and fixture builders.


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("oracle_root", type=Path)
    parser.add_argument("trace", type=Path)
    parser.add_argument("expected", type=Path)
    args = parser.parse_args()
    with args.trace.open("w") as trace, args.expected.open("w") as expected:
        capture(args.oracle_root.resolve(), trace, expected)


if __name__ == "__main__":
    main()
