"""Freeze local replay expectations with the original Python modules at 46e36e9."""

import argparse
import ast
import copy
import math
import subprocess
import sys
import time
from dataclasses import fields
from pathlib import Path
from types import SimpleNamespace

REVISION = "46e36e93fdd5047193ca7bcf738ca0569772e8b8"


def load_oracle(root):
    def git(*args):
        return subprocess.check_output(["git", "-C", str(root), *args], text=True)

    source = "ros2/src/senior_mapping"
    perception = "ros2/src/senior_perception"
    if git("rev-parse", "HEAD").strip() != REVISION:
        raise ValueError(f"expected oracle checkout at {REVISION}")
    imported_roots = source, perception, "contracts/src", "vehicle_core"
    sys.path[:0] = [str(root / path) for path in (source, perception, "contracts/src", ".")]

    from senior_mapping import fixed_evidence  # Loads the original accumulator and raster.
    from senior_mapping.evidence import OccupancyThresholds

    if fixed_evidence.FreeSpaceAccumulator.__module__ != "senior_mapping.occupancy":
        raise ValueError("unexpected accumulator implementation")

    for name, module in tuple(sys.modules.items()):
        if name.split(".")[0] not in {
            "senior_mapping",
            "senior_perception",
            "senior_contracts",
            "vehicle_core",
        } or not getattr(module, "__file__", None):
            continue
        path = Path(module.__file__).resolve().relative_to(root)
        if not any(path.is_relative_to(area) for area in imported_roots):
            raise ValueError(f"unexpected oracle import: {path}")
        if path.read_bytes() != subprocess.check_output(
            ["git", "-C", str(root), "show", f"{REVISION}:{path}"]
        ):
            raise ValueError(f"oracle import differs from {REVISION}: {path}")

    # Read production threshold literals without starting the old runtime.
    session = f"{source}/senior_mapping/native_session.py"
    calls = [
        node
        for node in ast.walk(ast.parse(git("show", f"{REVISION}:{session}")))
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "OccupancyThresholds"
    ]
    (call,) = calls
    return OccupancyThresholds(*(ast.literal_eval(value) for value in call.args))


def fixture_priors(thresholds):
    from senior_mapping.evidence import CellEvidence, VerifiedBasis
    from senior_mapping.fixed_evidence import FixedEvidenceConsumer
    from senior_mapping.occupancy import FreeSpaceAccumulator
    from senior_mapping.references import CellBinding, LegacyAnchorBinding, LegacyBase
    from senior_mapping.workspace import WorkspaceGrid

    from vehicle_core.values import MapRef, Pose2D

    result = {}

    class PriorProbe(FreeSpaceAccumulator):
        def update(self, scan, basis, *, initial_belief):
            for cell in ((0, 0), (1, 0), (2, 0)):
                result[cell] = initial_belief(cell)
            return set()

    ref, identity = MapRef("replay", 1), Pose2D(0, 0, 0)
    r = thresholds.cell_size_m
    grid = WorkspaceGrid(ref, "current", 3, 1, r, identity, bytes((255, 100, 100)))
    base = WorkspaceGrid(ref, "base", 3, 1, r, identity, bytes((255, 255, 100)))
    evidence = CellEvidence((2, 0), "a", 3, 0, 0.0, 2.0, "geometric_confirmation")
    binding = CellBinding(evidence, 2.5 * r, 0.5 * r, identity, False)
    anchors = LegacyAnchorBinding(
        "a", identity, (2,), ((2 * r, 0, 3 * r, 0, 3 * r, r, 2 * r, r),), (binding,)
    )
    legacy = LegacyBase("a" * 64, base, "legacy", "b" * 64, "replay", b"\x04", (anchors,))
    cut = SimpleNamespace(grid=grid, legacy_base=legacy, free_tiles=(), supports=())
    basis = VerifiedBasis("a", identity, identity, 1, "a" * 64, ref, "r")
    consumer = FixedEvidenceConsumer(thresholds, profile=None, clock=lambda: 0)
    consumer._prepare_free_tiles(None, basis, cut, PriorProbe(thresholds), 1)
    return result


def write_trace(stream, thresholds, profile):
    def row(*values):
        print(*values, file=stream)

    r = thresholds.cell_size_m
    priors = {} if profile else fixture_priors(thresholds)
    row("P", len(priors))
    for (x, y), value in sorted(priors.items()):
        row(x, y, value)

    def frame(scope, stamp, steady, rays, *, digest="a", anchor="a", capture=1, clock=1):
        row(
            "F",
            stamp,
            steady,
            "backend",
            "bridge",
            capture,
            clock,
            scope,
            digest * 64,
            anchor,
            len(rays),
        )
        for ray in rays:
            row(*ray)

    def hit(x0, y0, x1, y1):
        return ("hit", (x0 + 0.5) * r, (y0 + 0.5) * r, (x1 + 0.5) * r, (y1 + 0.5) * r)

    if profile:
        rays = [
            (
                "hit",
                0.001,
                0.001,
                0.012 + 5 * math.cos(i * math.tau / 720),
                0.019 + 5 * math.sin(i * math.tau / 720),
            )
            for i in range(720)
        ]
        for i in range(300):
            frame("profile", i + 1, i * 100_000_000, rays)
        return

    for segment in (
        (0.025, 0.025, 0.175, 0.175),
        (0.175, 0.175, -0.125, -0.125),
        (0.1, -0.05, -0.1, -0.05),
        (-0.15, -0.05, 0.1, -0.05),
        (math.nextafter(0.1, 0), -0.05, 0.1, -0.05),
        (0.025, 0.125, 0.1, 0.05),
        (0.05, -0.05, 0.05, -0.05),
    ):
        row("D", r, *segment)

    cross, end = hit(10, 0, 13, 0), hit(10, 0, 11, 0)
    for scope, rays in (("order1", [cross, end]), ("order2", [end, cross])):
        for i in range(3):
            frame(scope, i, i * 500_000_000, rays * 3)
        for i in range(3, 7):
            frame(scope, i, i * 500_000_000, [cross])

    beam = hit(0, 0, 4, 0)
    for stamp, steady in (
        (10, 0),
        (10, 800_000_000),
        (9, 1_000_000_000),
        (11, 1_000_000_000),
        (12, 1_100_000_000),
        (13, 1_200_000_000),
        (14, 1_300_000_000),
        (15, 1_400_000_000),
    ):
        frame("prior", stamp, steady, [beam] * 3)
    frame("prior", 16, 1_500_000_000, [hit(1, 0, 1, 0)] * 5)
    for i in range(6):
        frame("prior", 17 + i, 1_600_000_000 + i * 250_000_000, [beam])
    for i in range(4):
        frame("prior", i, i * 500_000_000, [beam], digest="b")
    for i in range(3):
        frame("prior", i, i * 500_000_000, [beam], digest="b", anchor="b")
    for i in range(3):
        frame("prior", i, i * 500_000_000, [beam], digest="b", anchor="b", capture=2)
    for i in range(3):
        frame("prior", i, i * 500_000_000, [beam], digest="b", anchor="b", capture=2, clock=2)

    for i, steady in enumerate((2_000_000_000, 1, 2, 2_999_999_999, 3_000_000_000)):
        frame("span", i, steady, [hit(10, 0, 11, 0)])

    # Actual ingress represents no-return by an invalid beam; clear is also skipped.
    for i in range(4):
        frame(
            "empty",
            i,
            i * 500_000_000,
            [
                ("no_return", 0.025, 0.025, 1e8, 1e8),
                ("self", 0.025, 0.025, 0.175, 0.025),
                ("clear", 0.025, 0.025, 0.175, 0.025),
                ("invalid", 0.025, 0.025, 0.175, 0.025),
                beam,
            ],
        )
    frame("empty", 4, 2_000_000_000, [])
    frame("empty", 4, 3_000_000_000, [beam])

    short = hit(10, 0, 11, 0)
    frame("overflow", 0, 0, [short])
    frame("overflow", 1, 500_000_000, [short, hit(0, 1, 8191, 1)])
    frame("overflow", 1, 500_000_000, [short])
    frame("overflow", 2, 1_000_000_000, [short, hit(0, 1, 8191, 1)], digest="b")
    frame("overflow", 2, 1_000_000_000, [short])
    frame("ray_limit", 0, 0, [hit(0, 1, 8190, 1)])
    strips = [hit(0, y, 8000, y) for y in range(10, 22)]
    frame("free_limit", 0, 0, strips + [hit(0, 22, 4001, 22)])
    frame("free_limit", 0, 0, strips + [hit(0, 22, 4000, 22)])
    frame("free_limit", 0, 0, strips + [hit(0, 22, 3987, 22)])
    frame("free_limit", 1, 1, [hit(0, 23, 1, 23)])
    frame("free_limit", 1, 1, [strips[0]])


def replay(stream, thresholds, profile):
    from senior_mapping.evidence import VerifiedBasis
    from senior_mapping.occupancy import FreeSpaceAccumulator, _segment_cells
    from senior_mapping.shared_scan import Beam, QualifiedScan, ScanKey
    from senior_perception.vision.raw_capture import RawCaptureHeader

    from vehicle_core.errors import DomainError
    from vehicle_core.sample_time import SampleTime
    from vehicle_core.values import MapRef, Pose2D

    identity, ref = Pose2D(0, 0, 0), MapRef("replay", 1)
    accumulator = FreeSpaceAccumulator(thresholds)
    tag, count = next(stream).split()
    if tag != "P":
        raise ValueError("missing priors")
    priors = {}
    for _ in range(int(count)):
        x, y, value = next(stream).split()
        priors[int(x), int(y)] = float(value)

    def prior(cell):
        return priors.get(cell, 0.0)

    def emit(tag, status, cells):
        print(tag, status, len(cells), *(value for cell in cells for value in cell))

    durations = []
    for line in stream:
        tag, *values = line.split()
        if tag == "D":
            size, *segment = map(float, values)
            emit("D", 0, _segment_cells(*segment, size))
            continue
        if tag != "F":
            raise ValueError(f"unknown replay tag {tag}")
        stamp, steady, backend, bridge, capture, clock, generation, digest, anchor, count = values
        stamp, steady, capture, clock = map(int, (stamp, steady, capture, clock))
        header = RawCaptureHeader(
            SampleTime(stamp, stamp, steady, steady, clock),
            "laser",
            "raw",
            "bridge_gid",
            "epoch",
            bridge,
            capture,
            1,
            True,
            "",
        )
        beams = []
        for i in range(int(count)):
            kind, x0, y0, x1, y1 = next(stream).split()
            point = float(x1), float(y1)
            if kind == "no_return":
                kind, point = "invalid", None
            beams.append(Beam(i, (float(x0), float(y0)), point, kind))
        scan = QualifiedScan(
            ScanKey.of(backend, header),
            header,
            "g",
            identity,
            tuple(beams),
            steady + 500_000_000,
            "host",
        )
        basis = VerifiedBasis(anchor, identity, identity, 1, digest, ref, generation)
        # Conformance stages exactly like FixedEvidenceConsumer. The separate
        # overflow-free CPU trace times the original accumulator directly.
        candidate = accumulator if profile else copy.deepcopy(accumulator)
        old = candidate.previous
        token = (scan.key.source, generation, digest, anchor)
        status = int(
            candidate.anchor == token and old is not None and stamp <= old.capture.time.stamp_ns
        )
        start = time.perf_counter_ns()
        try:
            qualified = candidate.update(scan, basis, initial_belief=prior)
        except DomainError as error:
            if profile:
                raise
            status = {
                "fixed_capacity: free ray": 2,
                "fixed_capacity: free scan": 3,
                "fixed_capacity: free confidence": 4,
            }[str(error)]
            qualified = set()
        else:
            accumulator = candidate
        elapsed = time.perf_counter_ns() - start
        if profile:
            durations.append(elapsed)
        emit("F", status, sorted(qualified))
    if durations:
        durations.sort()
        print(
            f"core frames={len(durations)} p50_ns={durations[(len(durations) - 1) // 2]}"
            f" p95_ns={durations[math.ceil(0.95 * len(durations)) - 1]}"
            f" max_ns={durations[-1]}",
            file=sys.stderr,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("oracle_root", type=Path)
    parser.add_argument("mode", choices=("generate", "replay", "parameters"))
    parser.add_argument("trace", type=Path, nargs="?")
    parser.add_argument("--profile", action="store_true")
    args = parser.parse_args()
    thresholds = load_oracle(args.oracle_root.resolve())
    if args.mode == "generate":
        with args.trace.open("w") as stream:
            write_trace(stream, thresholds, args.profile)
    elif args.mode == "replay":
        with args.trace.open() as stream:
            replay(stream, thresholds, args.profile)
    else:
        for field in fields(thresholds):
            print(field.name, getattr(thresholds, field.name))


if __name__ == "__main__":
    main()
