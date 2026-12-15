"""Offline synthetic replay. Default compares 377f3046 to itself.
Use --candidate working or --candidate REV for a second source tree.
"""

import argparse
import functools
import hashlib
import json
import math
import os
import platform
import shutil
import statistics
import subprocess
import tempfile
from pathlib import Path
from typing import NamedTuple

TESTS = Path(__file__).resolve().parent
ROOT = TESTS.parents[2]
NATIVE = "minimal_vehicle/native"
BASE = "377f3046"
SOURCES = (
    "free_evidence fixed_projection fixed_raster geometry_tracker "
    "stable_evidence stable_checkpoint cell_evidence mapping_evidence"
).split()
FLAGS = ["-std=c++17", "-O2", "-DNDEBUG", "-ffp-contract=off"]
CXX = os.environ.get("CXX", "clang++")


def output(*args):
    return subprocess.check_output(args, cwd=ROOT, text=True).strip()


def diagnostic_headers(source, directory):
    """Instrument temporary copies only. The release binary has no diagnostic hooks."""
    adaptive = "metrics() const" in (source / "tracking_consistency.hpp").read_text()
    hooks = (
        {
            "local_surface.hpp": [
                ("Neighbourhood& read(Pixel centre) {", "read"),
                ("area.fitted = true;", "scales"),
            ],
            "local_wall_fit.hpp": [("++metrics_.iterations;", "iterations")],
        }
        if adaptive
        else {
            "local_wall_fit.hpp": [
                ("Point hit, Point centre) {", "add"),
                ("unsigned samples) const {", "solve"),
            ],
        }
    )
    directory.mkdir()
    shutil.copyfile(source / "tracking_consistency.hpp", directory / "tracking_consistency.hpp")
    for name, markers in hooks.items():
        text = (source / name).read_text()
        for marker, field in markers:
            if text.count(marker) != 1:
                raise ValueError(f"update diagnostic hook for {name} {marker}")
            timer = f"diagnostic::Timer timer{{diagnostic::costs.{field}}};"
            text = text.replace(marker, marker + "\n        " + timer)
        (directory / name).write_text(text)
    return ["-DFIT_DIAGNOSTIC", "-I", directory] + (["-DADAPTIVE_METRICS"] if adaptive else [])


def build(rev, directory, headers=None):
    directory.mkdir()
    if rev == "working":
        source = ROOT / NATIVE
        version = output("git", "rev-parse", "HEAD")
    else:
        version = output("git", "rev-parse", "--verify", rev + "^{commit}")
        archive = directory / "source.tar"
        subprocess.run(["git", "archive", "-o", archive, version, NATIVE], cwd=ROOT, check=True)
        subprocess.run(["tar", "-xf", archive], cwd=directory, check=True)
        source = directory / NATIVE
    if headers:
        if rev == "working":
            source = Path(shutil.copytree(source, directory / "working"))
        for path in headers.glob("*.hpp"):
            shutil.copyfile(path, source / path.name)
    binary = directory / "bench"
    paths = [source / (name + ".cpp") for name in SOURCES]
    # Compile the core once. Diagnostics change only inline tracking code.
    objects = []
    for path in paths:
        obj = directory / (path.stem + ".o")
        subprocess.run([CXX, *FLAGS, "-I", source, "-c", path, "-o", obj], check=True)
        objects.append(obj)
    diagnostic = diagnostic_headers(source, directory / "instrumented")
    for executable, extra in ((binary, []), (directory / "diagnostic", diagnostic)):
        subprocess.run(
            [
                CXX,
                *FLAGS,
                *extra,
                "-I",
                source,
                TESTS / "adaptive_benchmark.cpp",
                *objects,
                "-o",
                executable,
            ],
            check=True,
        )
    digest = hashlib.sha256()
    for path in sorted(paths + list(source.glob("*.hpp"))):
        digest.update(path.name.encode())
        digest.update(path.read_bytes())
    return binary, {"revision": version, "source_sha256": digest.hexdigest()}


def percentile(values, fraction):
    return sorted(values)[math.ceil(len(values) * fraction) - 1]


@functools.lru_cache(None)
def quality(targets, pixels):
    # Assign every stable cell to its nearest truth sample, without trimming
    # outliers. Coverage requires a cell within one 3 cm pitch of the sample.
    groups = {}
    for name, *_ in targets:
        groups.setdefault(name, {"errors": [], "widths": [], "truth": 0, "covered": 0})
        groups[name]["truth"] += 1
    covered = set()
    for x, y in pixels:
        idx = min(
            range(len(targets)), key=lambda i: (targets[i][1] - x) ** 2 + (targets[i][2] - y) ** 2
        )
        name, u, v, nx, ny = targets[idx]
        distance = math.hypot(x - u, y - v)
        # Grid origins and truth use different floating-point addition orders.
        if distance <= 0.03 or math.isclose(distance, 0.03, rel_tol=0, abs_tol=1e-14):
            covered.add(idx)
        group = groups[name]
        residual = (x - u) * nx + (y - v) * ny
        if name in ("curve", "pillar"):
            radius = 2 if name == "curve" else 0.1
            residual = math.hypot(x - u + radius * nx, y - v + radius * ny) - radius
        group["errors"].append(residual)
        group["widths"].append(0.03 * (abs(nx) + abs(ny)))
    for idx in covered:
        groups[targets[idx][0]]["covered"] += 1
    for group in groups.values():
        errors = group.pop("errors")
        widths = group.pop("widths")
        group.update(
            cells=len(errors),
            coverage=group["covered"] / group["truth"],
            center_m=statistics.median(errors) if errors else None,
            thickness_m=(
                percentile(errors, 0.95) - percentile(errors, 0.05) + statistics.mean(widths)
            )
            if errors
            else None,
        )
    return groups


class Frame(NamedTuple):
    beams: int
    hits: int
    cpu: float
    wall: float
    fit: bool
    writable: bool
    lost: bool
    registered: bool
    bridge: bool
    scheduled: bool
    prior: list
    estimate: list
    active: list

    @classmethod
    def parse(cls, fields):
        poses = list(map(float, fields[10:]))
        return cls(
            int(fields[0]),
            int(fields[1]),
            float(fields[2]),
            float(fields[3]),
            *(bool(int(v)) for v in fields[4:10]),
            poses[:3],
            poses[3:6],
            poses[6:],
        )


def errors(poses):
    if not poses:
        return None
    dx, dy, yaw = zip(*poses, strict=True)
    return dict(
        count=len(poses),
        pose_rmse_m=math.sqrt(statistics.mean(x * x + y * y for x, y in zip(dx, dy, strict=True))),
        yaw_rmse_rad=math.sqrt(statistics.mean(a * a for a in yaw)),
        x_mae_m=statistics.mean(map(abs, dx)),
        y_mae_m=statistics.mean(map(abs, dy)),
    )


def diagnostics(scene, frames, mode):
    details = []
    rows = scene.pop("rows", {})
    for i, frame in enumerate(frames):
        event = "observe" if mode == "observe" else "unregistered"
        if frame.registered:
            event = "registered"
        elif mode == "core" and not frame.writable:
            event = "bridge" if frame.bridge else "isolated"
        details.append(
            dict(
                circle=i + 1,
                hits=frame.hits,
                event=event,
                scheduled=frame.scheduled,
                writable=frame.writable,
                has_fit=frame.fit,
                prior=frame.prior,
                estimate=frame.estimate,
                active=frame.active if mode == "core" else None,
                stable_rows=rows.get(i, []),
                metrics=scene["costs"][i],
            )
        )
    scene["timeline"] = details
    scene["mean_costs"] = {
        key: statistics.mean(c[key] for c in scene["costs"]) for key in scene["costs"][0]
    }
    del scene["costs"]


def measure(binary, mode):
    scenes = {}
    all_frames = []
    for line in output(binary, mode).splitlines():
        key, *fields = line.split()
        if key == "scene":
            scene = {"generation_ms": float(fields[1]), "frames": [], "pixels": [], "targets": []}
            scenes[fields[0]] = scene
        elif key in ("adaptive", "legacy"):
            names = (
                "read_us scales_us iterations_us centres reused pixels scales "
                "chosen_radius_sum surfaces pairs iterations rank"
                if key == "adaptive"
                else "add_us solve_us"
            ).split()
            scene.setdefault("costs", []).append(dict(zip(names, map(float, fields), strict=True)))
        elif key == "row":
            rows = scene.setdefault("rows", {}).setdefault(len(scene["frames"]), [])
            rows.append(dict(segment=fields[0], dy_m=float(fields[1]), cells=int(fields[2])))
        elif key == "frame":
            scene["frames"].append(Frame.parse(fields))
        elif key == "target":
            scene["targets"].append((fields[0], *map(float, fields[1:])))
        elif key == "pixel":
            scene["pixels"].append(tuple(map(float, fields)))
        elif key == "totals":
            scene.update(
                zip(
                    ("registered", "isolated", "commits", "committed_hits", "bridges"),
                    map(int, fields),
                    strict=True,
                )
            )
        elif key == "rss_bytes":
            rss = int(fields[0])
        else:
            raise ValueError(line)
    for scene in scenes.values():
        frames = scene.pop("frames")
        all_frames.extend(frames)
        wall = [f.wall for f in frames]
        scene.update(
            circles=len(frames),
            beams=sum(f.beams for f in frames),
            hits=sum(f.hits for f in frames),
            cpu_ms=statistics.mean(f.cpu for f in frames),
            wall_ms=statistics.mean(wall),
            p95_ms=percentile(wall, 0.95),
        )
        if mode == "observe":
            scene["isolated"] = sum(not f.writable for f in frames)
        if mode != "fixed":
            scene.update(
                fits=sum(f.fit for f in frames),
                writable=sum(f.writable for f in frames),
                lost=sum(f.lost for f in frames),
                estimate=errors([f.estimate for f in frames]),
                fit_only=errors([f.estimate for f in frames if f.fit]),
                prior=errors([f.prior for f in frames]),
            )
        if mode != "observe":
            committed = [f for f in frames if mode == "fixed" or f.writable]
            scene.update(
                active=errors([f.active for f in frames]),
                adopted=errors([f.active for f in committed]),
                formal=errors([f.active for f in committed if f.registered]),
                retained=errors([f.active for f in committed if not f.registered]),
                bridge=errors([f.active for f in frames if f.bridge]),
                isolated_estimate=errors(
                    [f.estimate for f in frames if not f.writable and mode == "core"]
                ),
            )
        if "costs" in scene:
            diagnostics(scene, frames, mode)
        targets, pixels = tuple(scene.pop("targets")), tuple(scene.pop("pixels"))
        if mode != "observe":
            scene["segments"] = quality(targets, pixels)
            scene["unregistered"] = scene["commits"] - scene["registered"]
            if scene["commits"] + scene["isolated"] != len(frames):
                raise ValueError("unaccounted circle")
    wall = [f.wall for f in all_frames]
    return {
        "scenes": scenes,
        "cpu_ms": statistics.mean(f.cpu for f in all_frames),
        "wall_ms": statistics.mean(wall),
        "p95_ms": percentile(wall, 0.95),
        "rss_bytes": rss,
    }


def compare(samples):
    result = {}
    for metric in ("cpu_ms", "wall_ms", "p95_ms", "rss_bytes"):
        base, candidate = ([s[metric] for s in group] for group in samples)
        avg = statistics.mean(base)
        delta = statistics.mean(candidate) - avg
        result[metric] = dict(
            base=avg,
            candidate=statistics.mean(candidate),
            delta=delta,
            percent=100 * delta / avg if avg else None,
            paired_sd=statistics.pstdev(b - a for a, b in zip(base, candidate, strict=True)),
        )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", default=BASE)
    parser.add_argument("--candidate")
    parser.add_argument(
        "--headers", type=Path, help="overlay frozen candidate .hpp files in a private copy"
    )
    parser.add_argument("--rounds", type=int, default=4)
    args = parser.parse_args()
    if args.candidate is None:
        args.candidate = args.base
    if args.rounds < 1:
        parser.error("at least one measured pair is needed")
    report = {
        "input": "synthetic",
        "platform": platform.platform(),
        "flags": FLAGS,
        "compiler": output(CXX, "--version"),
        "rounds": args.rounds,
        "harness": {
            p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in (
                TESTS / "adaptive_benchmark.cpp",
                TESTS / "adaptive_trajectory.hpp",
                Path(__file__),
            )
        },
    }
    with tempfile.TemporaryDirectory() as temp:
        base, report["base"] = build(args.base, Path(temp) / "base")
        if args.headers and not list(args.headers.glob("*.hpp")):
            parser.error("no candidate headers found")
        if args.candidate == args.base and not args.headers:
            candidate, report["candidate"] = base, report["base"]
        else:
            candidate, report["candidate"] = build(
                args.candidate, Path(temp) / "candidate", args.headers
            )
        binaries = [base, candidate]
        hashes = [hashlib.sha256(output(b, "input").encode()).hexdigest() for b in binaries]
        if hashes[0] != hashes[1]:
            raise ValueError("different raw input")
        report["input_sha256"] = hashes[0]
        for mode in ("observe", "core", "fixed"):
            for binary in binaries:
                measure(binary, mode)
            samples = [[], []]
            for i in range(args.rounds):
                for side in (0, 1) if i % 2 == 0 else (1, 0):
                    samples[side].append(measure(binaries[side], mode))
            report[mode] = {
                "summary": compare(samples),
                "base": samples[0],
                "candidate": samples[1],
            }
            if mode != "fixed":
                report[mode]["diagnostics"] = {}
                for side, binary in zip(("base", "candidate"), binaries, strict=True):
                    scenes = measure(binary.with_name("diagnostic"), mode)["scenes"]
                    details = {}
                    for name, scene in scenes.items():
                        details[name] = {k: scene.pop(k) for k in ("timeline", "mean_costs")}
                        expected = report[mode][side][0]["scenes"][name]
                        for key in ("generation_ms", "cpu_ms", "wall_ms", "p95_ms"):
                            scene.pop(key)
                        if any(expected[k] != v for k, v in scene.items()):
                            raise ValueError(f"diagnostics changed {side} {mode} {name}")
                    report[mode]["diagnostics"][side] = details
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
