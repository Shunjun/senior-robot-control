"""C1/C10 offline A/B measurement on frozen input, never opens hardware or ROS.

A is the original replay target, B the adapter linked to the exact same matcher target.
Process CPU/RSS includes input parsing and stdout. Per-frame seconds is the original
matcher call in both targets; B total_seconds additionally includes scan parsing,
IMU sidecar consumption, body conversion and telemetry encoding, excluding stdout/DDS.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import platform
import statistics
import subprocess
import threading
import time
from pathlib import Path


def sha(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def quantiles(values: list[float]) -> dict[str, float | None]:
    """Nearest-rank quantiles, explicitly the same definition for both targets."""
    ordered = sorted(values)
    return {
        name: ordered[max(0, math.ceil(fraction * len(ordered)) - 1)] if ordered else None
        for name, fraction in (("p50", 0.5), ("p95", 0.95), ("max", 1))
    }


def input_cadence(path: Path) -> dict:
    stamps = []
    intervals = []
    previous = None
    resets = 0
    for line in path.read_text().splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == "R":
            previous = None
            resets += 1
        if fields[0] == "S":
            seconds, _, fraction = fields[1].partition(".")
            stamp = int(seconds) * 10**9 + int(fraction.ljust(9, "0"))
            stamps.append(stamp)
            if previous is not None:
                intervals.append(stamp - previous)
            previous = stamp
    positive = [value for value in intervals if value > 0]
    return {
        "limits_header": path.read_text().splitlines()[0],
        "frames": len(stamps),
        "reset_records": resets,
        "source_interval_ns": quantiles(intervals),
        "duplicate_intervals": intervals.count(0),
        "backwards_intervals": sum(value < 0 for value in intervals),
        "positive_interval_rate_hz": 1e9 * len(positive) / sum(positive) if positive else None,
        "note": "Measured source stamp cadence; R boundaries excluded, no configured Hz used.",
    }


def completed(row: dict) -> bool:
    if "completed_match" in row:
        return row["completed_match"]
    return row.get("diagnostics", {}).get("match.response", "not_computed") != "not_computed"


def run(command: list[str], source: Path, destination: Path) -> tuple[dict, list[dict]]:
    rss = []
    finished = threading.Event()
    with (
        source.open("rb") as stream,
        destination.open("wb") as output,
        destination.with_suffix(".stderr").open("wb") as errors,
    ):
        start = time.perf_counter()
        process = subprocess.Popen(command, stdin=stream, stdout=output, stderr=errors)

        def sample_rss():
            while not finished.is_set():
                try:
                    for line in Path(f"/proc/{process.pid}/status").read_text().splitlines():
                        if line.startswith("VmRSS:"):
                            rss.append(int(line.split()[1]) * 1024)
                except (FileNotFoundError, ProcessLookupError):
                    pass
                finished.wait(0.02)

        sampler = threading.Thread(target=sample_rss)
        sampler.start()
        _, status, usage = os.wait4(process.pid, 0)
        elapsed = time.perf_counter() - start
        process.returncode = os.waitstatus_to_exitcode(status)
        finished.set()
        sampler.join()
        if process.returncode:
            raise RuntimeError(f"replay exited {process.returncode}; inspect {errors.name}")
    rows = [json.loads(line) for line in destination.read_text().splitlines()]
    cpu = usage.ru_utime + usage.ru_stime
    middle = rss[len(rss) // 10 : len(rss) - len(rss) // 10] or rss
    return {
        "command": command,
        "frames": len(rows),
        "valid_frames": sum(row["valid"] for row in rows),
        "completed_matches": sum(completed(row) for row in rows),
        "wall_s": elapsed,
        "user_s": usage.ru_utime,
        "system_s": usage.ru_stime,
        "single_core_cpu_percent": 100 * cpu / elapsed,
        "cpu_us_per_input_frame": cpu * 1e6 / len(rows) if rows else None,
        "frames_per_wall_s": len(rows) / elapsed,
        "peak_rss_bytes": usage.ru_maxrss * 1024,
        "rss_samples": len(rss),
        "middle_80_percent_rss_median_bytes": statistics.median(middle) if middle else None,
        "rss_last_minus_first_bytes": rss[-1] - rss[0] if len(rss) > 1 else None,
        "core_all_frame_s": quantiles([row["seconds"] for row in rows]),
        "core_completed_match_s": quantiles([row["seconds"] for row in rows if completed(row)]),
        "core_valid_frame_s": quantiles([row["seconds"] for row in rows if row["valid"]]),
        "adapter_parse_encode_all_frame_s": quantiles(
            [row["total_seconds"] for row in rows if "total_seconds" in row]
        ),
    }, rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--asset-kind", choices=("gazebo_filtered", "n10plus_raw", "synthetic"), required=True
    )
    parser.add_argument(
        "--extrinsics", type=float, nargs=3, metavar=("X", "Y", "YAW"), required=True
    )
    parser.add_argument("--imu", type=Path)
    parser.add_argument("--cpu", type=int, required=True)
    args = parser.parse_args()
    if platform.system() != "Linux":
        parser.error("CPU affinity and peak RSS measurement require the Ubuntu/Linux host")
    args.output.mkdir(parents=True, exist_ok=False)
    binaries = [args.build / "scan_matcher_replay", args.build / "vehicle_telemetry_replay"]
    source_root = Path(__file__).resolve().parents[1]
    motion = source_root / "ros2/src/senior_motion_estimation"
    files = [
        args.input,
        args.build / "CMakeCache.txt",
        *binaries,
        motion / "src/scan_matcher.cpp",
        motion / "src/match_diagnostics.cpp",
        motion / "src/point_index.hpp",
        motion / "include/senior_motion_estimation/scan_matcher.hpp",
    ]
    files += list(args.build.glob("CMakeFiles/*/flags.make"))
    if args.imu is not None:
        files.append(args.imu)
    cache = (args.build / "CMakeCache.txt").read_text()
    compiler = next(
        line.split("=", 1)[1]
        for line in cache.splitlines()
        if line.startswith("CMAKE_CXX_COMPILER:FILEPATH=")
    )
    identity = {
        "asset_kind": args.asset_kind,
        "machine": platform.uname()._asdict(),
        "compiler": subprocess.check_output([compiler, "--version"], text=True),
        "affinity_cpu": args.cpu,
        "extrinsics": args.extrinsics,
        "cadence": input_cadence(args.input),
        "quantiles": "nearest rank ceil(p*N), no interpolation",
        "sha256": {str(path.resolve()): sha(path) for path in files},
        "dependencies": {},
        "measurements": [],
        "equivalence": True,
        "scope": (
            "Offline fastest replay only; excludes ROS/DDS/Agent/browser, no real-time CPU claim."
        ),
    }
    governor = Path(f"/sys/devices/system/cpu/cpu{args.cpu}/cpufreq/scaling_governor")
    identity["cpu_governor"] = governor.read_text().strip() if governor.exists() else None
    identity["cpu_max"] = (
        Path("/sys/fs/cgroup/cpu.max").read_text().strip()
        if Path("/sys/fs/cgroup/cpu.max").exists()
        else None
    )
    for binary in binaries:
        linked = subprocess.check_output(["ldd", str(binary)], text=True)
        identity["dependencies"][binary.name] = linked
        for word in linked.split():
            path = Path(word)
            if word.startswith("/") and path.is_file():
                identity["sha256"][str(path.resolve())] = sha(path)
    commands = [["taskset", "-c", str(args.cpu), str(binary.resolve())] for binary in binaries]
    commands[1] += [str(value) for value in args.extrinsics]
    if args.imu is not None:
        commands[1].append(str(args.imu.resolve()))
    keys = ("stamp_ns", "start_ns", "valid", "reason", "sensor_delta")
    for iteration in range(6):
        results = {}
        for index in (0, 1) if iteration % 2 == 0 else (1, 0):
            name = "A" if index == 0 else "B"
            measured, rows = run(
                commands[index], args.input, args.output / f"{iteration}-{name}.jsonl"
            )
            results[name] = [{key: row[key] for key in keys} for row in rows]
            measured.update(iteration=iteration, side=name, warmup=iteration == 0)
            identity["measurements"].append(measured)
        identity["equivalence"] &= results["A"] == results["B"]
        (args.output / "report.json").write_text(json.dumps(identity, indent=2) + "\n")
    print(args.output / "report.json")
    if not identity["equivalence"]:
        raise SystemExit("Original and adapter matcher outputs differ; inspect retained rows")


if __name__ == "__main__":
    main()
