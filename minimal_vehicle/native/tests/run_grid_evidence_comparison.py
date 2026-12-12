"""Offline C++17 regression and interleaved same-input baseline comparison.

Run from any directory with Python 3 and clang++; writes only to a temporary
directory. The baseline is read from Git objects, without another checkout.
"""

import filecmp
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
NATIVE = ROOT / "minimal_vehicle/native"
BASE = "e2cbbd38"
SOURCES = (
    "free_evidence",
    "fixed_projection",
    "fixed_raster",
    "geometry_tracker",
    "stable_evidence",
    "stable_checkpoint",
    "cell_evidence",
    "mapping_evidence",
)
FLAGS = ["-std=c++17", "-O2", "-ffp-contract=off"]


def instrument_baseline(source):
    """Add clocks only to the approved source; never copy optimized algorithms."""
    header = source / "cell_evidence.hpp"
    text = header.read_text()
    timing = re.search(
        r"struct CellFrameTiming \{.*?\n\};", (NATIVE / "cell_evidence.hpp").read_text(), re.S
    ).group()
    text = text.replace("class CellEvidence {", timing + "\nclass CellEvidence {")
    text = text.replace(
        "bool check_historical_deadline = false);",
        "bool check_historical_deadline = false, CellFrameTiming* timing = nullptr);",
    )
    header.write_text(text)
    cpp = source / "cell_evidence.cpp"
    text = cpp.read_text().replace("#include <charconv>", "#include <charconv>\n#include <chrono>")
    text = text.replace(
        "std::uint64_t now, bool historical_deadline) {",
        "std::uint64_t now, bool historical_deadline, CellFrameTiming* timing) {\n"
        "    using Clock=std::chrono::steady_clock; "
        "const auto started=Clock::now();auto stage=started;\n"
        "    if(timing)*timing={};\n"
        "    const auto mark=[&](double CellFrameTiming::*field){"
        "if(!timing)return;const auto end=Clock::now();"
        "timing->*field=std::chrono::duration<double,std::milli>(end-stage).count();stage=end;};",
    )
    hooks = {
        "auto candidates = s.candidates;": "copy_ms",
        "const auto geometry = tracker.update(scan, profile, now, "
        "historical_deadline, &tracks);": "tracking_ms",
        "batch.minimum_extent = extent;": "rays_ms",
        "add_tiles(qualified.inferred_cells, FreeLayer::inferred);": "free_ms",
        "const bool candidate_change = candidate_world != s.candidate_world;": "candidates_ms",
        "s.last_stamp = scan.key.ros_stamp_ns;": "commit_ms",
    }
    for hook, field in hooks.items():
        if text.count(hook) != 1:
            raise RuntimeError("baseline timing hook changed: " + hook)
        text = text.replace(hook, hook + "\n    mark(&CellFrameTiming::" + field + ");")
    cpp.write_text(text)


def run(command):
    return subprocess.check_output(command, cwd=ROOT, text=True).strip()


def profile(executable):
    with tempfile.TemporaryFile() as capture:
        start = time.perf_counter()
        pid = os.posix_spawn(
            str(executable),
            [str(executable)],
            os.environ,
            file_actions=[
                (os.POSIX_SPAWN_DUP2, capture.fileno(), 1),
                (os.POSIX_SPAWN_DUP2, capture.fileno(), 2),
            ],
        )
        _, status, usage = os.wait4(pid, 0)
        wall = time.perf_counter() - start
        capture.seek(0)
        output = capture.read().decode().strip()
    if os.waitstatus_to_exitcode(status):
        raise RuntimeError(output)
    return {
        "output": output,
        "process_wall_s": wall,
        "process_user_s": usage.ru_utime,
        "process_system_s": usage.ru_stime,
        "peak_rss_bytes": usage.ru_maxrss * (1 if sys.platform == "darwin" else 1024),
    }


def build(source, output, baseline=False):
    output.mkdir()
    objects = []
    for name in SOURCES:
        obj = output / (name + ".o")
        run(
            [
                "clang++",
                *FLAGS,
                "-I" + str(source),
                "-c",
                str(source / (name + ".cpp")),
                "-o",
                str(obj),
            ]
        )
        objects.append(str(obj))
    names = ["grid_evidence_benchmark", "grid_crossing_benchmark"]
    if not baseline:
        # Other historical executables require separately frozen oracle traces.
        names += ["cell_evidence_test", "grid_surface_test", "grid_free_pages_test"]
    else:
        names += ["grid_legacy_runtime_fixture", "grid_free_pages_test"]
    for name in names:
        defines = ["-DMV_GRID_BASELINE"] if baseline else []
        run(
            [
                "clang++",
                *FLAGS,
                *defines,
                "-I" + str(source),
                str(NATIVE / "tests" / (name + ".cpp")),
                *objects,
                "-o",
                str(output / name),
            ]
        )
    return output / "grid_evidence_benchmark", names[1:]


def main():
    report = {
        "baseline": BASE,
        "flags": FLAGS,
        "compiler": run(["clang++", "--version"]),
        "python": run(["python3", "--version"]),
    }
    with tempfile.TemporaryDirectory(prefix="grid-evidence-") as temp:
        temp = Path(temp)
        before_source = temp / "source"
        before_source.mkdir()
        paths = run(
            ["git", "ls-tree", "-r", "--name-only", BASE, "minimal_vehicle/native"]
        ).splitlines()
        for path in paths:
            if Path(path).suffix not in (".hpp", ".cpp") or "/tests/" in path:
                continue
            payload = subprocess.check_output(["git", "show", BASE + ":" + path], cwd=ROOT)
            (before_source / Path(path).name).write_bytes(payload)
        instrument_baseline(before_source)
        before, _ = build(before_source, temp / "before", baseline=True)
        after, tests = build(NATIVE, temp / "after")
        prefix = temp / "legacy"
        run([str(before.parent / "grid_legacy_runtime_fixture"), str(prefix)])
        report["tests"] = {
            name: run(
                [
                    str(after.parent / name),
                    *(
                        [str(prefix)]
                        if name == "grid_surface_test"
                        else [str(temp / "paged.bin")]
                        if name == "grid_free_pages_test"
                        else []
                    ),
                ]
            )
            for name in tests
        }
        full = run([str(before.parent / "grid_free_pages_test"), str(temp / "full.bin")])
        if full != report["tests"]["grid_free_pages_test"]:
            raise RuntimeError("paged confidence differs from baseline full-map oracle")
        if not filecmp.cmp(temp / "full.bin", temp / "paged.bin", shallow=False):
            raise RuntimeError("full-map and paged runtime transcripts differ")
        with (temp / "full.bin").open("rb") as stream:
            report["full_map_transcript_sha256"] = hashlib.file_digest(stream, "sha256").hexdigest()
        report["full_map_transcript_bytes"] = (temp / "full.bin").stat().st_size
        report["full_map_oracle"] = full
        report["baseline_crossing"] = run([str(before.parent / "grid_crossing_benchmark")])
        report["runs"] = []
        digests = set()
        for iteration in range(3):
            for label, executable in (("before", before), ("after", after)):
                measured = profile(executable)
                output = measured["output"]
                digests.add(re.search(r"digest=(\d+)", output).group(1))
                report["runs"].append({"iteration": iteration, "version": label, **measured})
        report["identical_digests"] = len(digests) == 1
        report["semantic_change"] = (
            "Three-of-five stationary confirmation and hit uncertainty protection "
            "intentionally replace baseline semantics; paged storage is separately compared "
            "byte-for-byte against the full baseline map."
        )
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
