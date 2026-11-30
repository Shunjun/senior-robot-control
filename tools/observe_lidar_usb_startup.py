"""Host-only USB/startup report. Observe by default; --restart permits 1–3 CLI restarts.

Example: sudo python3 tools/observe_lidar_usb_startup.py --restart \
    --control-dir /home/wheeltec/ros2_shared_dir/senior-control --output /tmp/usb-run.jsonl
No USB reset, sysfs writes, motion commands or map requests are performed.
"""

import argparse
import datetime as dt
import json
import os
import queue
import re
import subprocess
import sys
import threading
import time
from pathlib import Path


def timestamp():
    return dt.datetime.now(dt.timezone.utc).isoformat(timespec="milliseconds")


def serial_snapshot(alias):
    result = {"alias": str(alias), "target": os.path.realpath(alias), "exists": alias.exists()}
    drivers, inaccessible = [], 0
    for process in Path("/proc").iterdir():
        if not process.name.isdecimal():
            continue
        try:
            executable = os.readlink(process / "exe").removesuffix(" (deleted)")
        except OSError:
            continue
        if Path(executable).name != "lslidar_driver_node":
            continue
        descriptors = []
        try:
            for fd in (process / "fd").iterdir():
                try:
                    target = os.readlink(fd)
                except OSError:
                    inaccessible += 1
                    continue
                device = target.removesuffix(" (deleted)")
                if Path(device).parent == Path("/dev") and Path(device).name.startswith("tty"):
                    descriptors.append(
                        {"fd": fd.name, "target": target, "deleted": device != target}
                    )
        except OSError:
            inaccessible += 1
        drivers.append({"pid": int(process.name), "serial_fds": descriptors})
    result.update(drivers=drivers, inaccessible_fds=inaccessible)
    return result


def journal_events(source, process, events, dropped):
    for line in process.stdout:
        try:
            record = json.loads(line)
        except ValueError:
            continue
        message = record.get("MESSAGE", "")
        if not isinstance(message, str):
            continue
        row = {
            "kind": source,
            "journal_time_us": record.get("__REALTIME_TIMESTAMP"),
            "pid": record.get("_PID"),
        }
        if source == "kernel":
            if not re.search(r"usb|ch343|ttyCH|xhci|over-current", message, re.I):
                continue
            row.update(
                message=message[:2000],
                disconnect="USB disconnect" in message,
                over_current="over-current" in message.lower(),
            )
        else:
            markers = []
            if re.search(r"serial.*open|open.*serial|串口", message, re.I):
                markers.append("serial_event")
            if re.search(r"camera.*(?:start|open)|capture.*start", message, re.I):
                markers.append("camera_start_or_open")
            if re.search(r"lslidar.*(?:init|open)|lidar.*success", message, re.I):
                markers.append("lidar_start_or_open")
            if not markers:
                continue
            # Store only event classes/device paths, never arbitrary service log contents.
            row.update(markers=markers, devices=re.findall(r"/dev/[A-Za-z0-9_./-]+", message))
        try:
            events.put_nowait(row)
        except queue.Full:
            dropped[0] += 1


def record_deleted(sample, baseline, discovered):
    identities = {
        (driver["pid"], fd["fd"], fd["target"])
        for driver in sample["drivers"]
        for fd in driver["serial_fds"]
        if fd["deleted"]
    }
    if baseline is None:
        return identities
    # A known baseline handle remains old even if it survives or reappears during restart.
    discovered.update(identities - baseline)
    return baseline


def observation_result(baseline, discovered, usb_disconnect):
    if discovered or usb_disconnect:
        return "新复现"
    return "既有异常" if baseline else "未复现"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--restart", action="store_true", help="explicitly restart the project")
    parser.add_argument("--attempts", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--control-dir", type=Path)
    parser.add_argument("--unit", default="senior-agent-*.service")
    parser.add_argument("--alias", type=Path, default=Path("/dev/wheeltec_lidar"))
    parser.add_argument("--before-seconds", type=float, default=10)
    parser.add_argument("--after-seconds", type=float, default=45)
    parser.add_argument("--restart-timeout", type=float, default=120)
    parser.add_argument("--output", type=Path, required=True, help="new private JSONL report")
    args = parser.parse_args()
    if sys.platform != "linux":
        parser.error("run on the Linux vehicle host, not inside the ROS container")
    if args.restart and (args.control_dir is None or not args.control_dir.is_absolute()):
        parser.error("--restart requires an absolute --control-dir")
    if not args.restart and args.attempts != 1:
        parser.error("--attempts requires --restart")
    if not all(
        0 < value <= 600
        for value in (args.before_seconds, args.after_seconds, args.restart_timeout)
    ):
        parser.error("observation/restart time limits must be in (0, 600] seconds")
    events, dropped = queue.Queue(maxsize=4096), [0]
    readers, journals = [], []
    outcomes = {"usb_disconnect": False, "deleted_serial": False, "over_current": False}
    restart = None
    baseline_deleted = None
    new_deleted = set()
    failures = []
    fd = os.open(args.output, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w", buffering=1) as report:

        def emit(row):
            report.write(json.dumps({"observed_at": timestamp(), **row}, ensure_ascii=False) + "\n")

        def observe(stage, attempt):
            nonlocal baseline_deleted
            sample = serial_snapshot(args.alias)
            baseline_deleted = record_deleted(sample, baseline_deleted, new_deleted)
            outcomes["deleted_serial"] = bool(baseline_deleted or new_deleted)
            emit({"kind": "snapshot", "stage": stage, "attempt": attempt, **sample})
            while True:
                try:
                    row = events.get_nowait()
                except queue.Empty:
                    break
                outcomes["usb_disconnect"] |= bool(row.get("disconnect"))
                outcomes["over_current"] |= bool(row.get("over_current"))
                emit({"stage": stage, "attempt": attempt, **row})

        def watch(seconds, stage, attempt):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                observe(stage, attempt)
                time.sleep(min(0.5, max(0, end - time.monotonic())))

        emit(
            {
                "kind": "start",
                "restart_enabled": args.restart,
                "attempt_limit": args.attempts if args.restart else 0,
            }
        )
        try:
            # //Compatible: vehicle systemd rejects ISO timestamps with a numeric UTC offset.
            since = dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")
            for source, selection in (("kernel", ["-k"]), ("service", ["-u", args.unit])):
                process = subprocess.Popen(
                    [
                        "journalctl",
                        "--no-pager",
                        "--follow",
                        "--output=json",
                        "--since",
                        since,
                        *selection,
                    ],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                )
                journals.append((source, process))
                reader = threading.Thread(
                    target=journal_events, args=(source, process, events, dropped), daemon=True
                )
                reader.start()
                readers.append(reader)
            for attempt in range(1, (args.attempts if args.restart else 1) + 1):
                watch(args.before_seconds, "before" if args.restart else "observe_only", attempt)
                if args.restart:
                    emit({"kind": "restart_requested", "attempt": attempt})
                    restart = subprocess.Popen(
                        [
                            "sudo",
                            "-n",
                            "senior-robot",
                            "docker",
                            "restart",
                            "--control-dir",
                            str(args.control_dir),
                        ],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                    )
                    deadline = time.monotonic() + args.restart_timeout
                    while restart.poll() is None and time.monotonic() < deadline:
                        observe("restarting", attempt)
                        time.sleep(0.5)
                    code = restart.poll()
                    emit({"kind": "restart_result", "attempt": attempt, "returncode": code})
                    if code != 0:
                        failures.append("restart_timeout" if code is None else "restart_failed")
                        break  # Never launch another CLI while the previous attempt is unresolved.
                    restart = None
                watch(args.after_seconds, "after" if args.restart else "observe_only", attempt)
        except (OSError, KeyboardInterrupt) as exc:
            failures.append(type(exc).__name__)
        finally:
            if restart is not None and restart.poll() is None:
                restart.terminate()  # Only this diagnostic's CLI, never a driver/controller PID.
                try:
                    restart.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    restart.kill()
                    restart.wait()
            for source, process in journals:
                if process.poll() is None:
                    process.terminate()
                try:
                    code = process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    code = process.wait()
                if code not in (0, -15):
                    failures.append(source + "_journal_unavailable")
            for reader in readers:
                reader.join(timeout=1)
            observe("finished", 0)
            emit(
                {
                    "kind": "summary",
                    **outcomes,
                    "dropped_events": dropped[0],
                    "limits": failures,
                    "baseline_deleted_serial": bool(baseline_deleted),
                    "new_deleted_serial": bool(new_deleted),
                    "baseline_deleted_identities": sorted(baseline_deleted or set()),
                    "new_deleted_identities": sorted(new_deleted),
                    "deleted_identity_fields": ["pid", "fd", "target"],
                    "result": observation_result(
                        baseline_deleted, new_deleted, outcomes["usb_disconnect"]
                    ),
                    "meaning": "仅描述本次观察，不证明USB过流硬件根因消失；权限不足需补充观察",
                }
            )
    print(args.output)
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
