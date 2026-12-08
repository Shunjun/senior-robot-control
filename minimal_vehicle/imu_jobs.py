"""Service-owned calibration jobs and a controlled, independent ROS worker process."""

import argparse
import asyncio
import hashlib
import json
import logging
import os
import signal
import sys
from dataclasses import asdict
from pathlib import Path

from senior_contracts.imu_calibration import ImuCalibrationStatus, ImuCalibrationSummary

from minimal_vehicle.imu_calibrate import CaptureConfig, capture
from minimal_vehicle.imu_calibration import Calibration, save_calibration
from minimal_vehicle.imu_job_storage import (
    CalibrationBusy,
    JobHistory,
    digest,
    profile_lock,
    sync_directory,
)

DURATION_SECONDS = 10
WORKER_TIMEOUT_SECONDS = 25
ACTIVE = {"waiting", "sampling"}
LOGGER = logging.getLogger(__name__)


def public_status(job: dict) -> ImuCalibrationStatus:
    """Project only bounded public fields, excluding planned content and local paths."""
    return ImuCalibrationStatus.model_validate(job["status"])


def reconcile(history: JobHistory, state: dict, *, reason: str = "service_interrupted") -> None:
    """Resolve abandoned jobs under the profile lock without ever resampling."""
    changed = False
    for job in state["jobs"].values():
        current = public_status(job)
        if current.state not in ACTIVE:
            continue
        intended = job.get("pending_hash")
        if (
            intended is not None
            and intended != job.get("prior_hash")
            and digest(history.profile) == intended
        ):
            record = Calibration(**job["pending_record"])
            result = ImuCalibrationStatus(
                job_id=current.job_id,
                state="saved",
                summary=ImuCalibrationSummary(
                    sample_count=record.sample_count, bias_z_rad_s=record.bias_z_rad_s
                ),
            )
        else:
            result = ImuCalibrationStatus(job_id=current.job_id, state="interrupted", reason=reason)
        job["status"] = result.model_dump(mode="json")
        changed = True
    if changed:
        history.write(state)


def worker_command(config_path: Path, job_id: str, descriptor: int) -> list[str]:
    """Build argv from server-owned paths and a validated business ID, never a shell."""
    return [
        sys.executable,
        "-m",
        "minimal_vehicle.imu_jobs",
        "--config",
        str(config_path),
        f"--job-id={job_id}",
        "--lock-fd",
        str(descriptor),
    ]


class ImuJobs:
    """One service instance; socket reconnections only reuse this manager and its journal."""

    def __init__(self, config_path: Path) -> None:
        self.config_path = config_path.resolve()
        config = CaptureConfig.read(self.config_path)
        self.history = JobHistory(config.output_path, config.robot_id, config.raw_topic)
        self.history.read()
        self._guard = asyncio.Lock()
        self._workers: dict[str, asyncio.subprocess.Process] = {}
        self._watchers: set[asyncio.Task] = set()
        self._closing = False

    def _status(
        self, job_id: str | None, reason: str = "service_interrupted"
    ) -> ImuCalibrationStatus:
        try:
            with profile_lock(self.history.profile):
                state = self.history.read()
                reconcile(self.history, state, reason=reason)
        except CalibrationBusy:
            state = self.history.read()
        selected = job_id if job_id is not None else state["latest"]
        if selected is None:
            return ImuCalibrationStatus(state="idle")
        job = state["jobs"].get(selected)
        return (
            public_status(job)
            if job is not None
            else ImuCalibrationStatus(job_id=selected, state="unknown")
        )

    async def status(self, job_id: str | None = None) -> ImuCalibrationStatus:
        """Query one ID, or current/latest, with no job creation or automatic retry."""
        return await asyncio.to_thread(self._status, job_id)

    async def start(self, job_id: str) -> ImuCalibrationStatus:
        """Durably admit and spawn, then immediately return without awaiting the measurement."""
        async with self._guard:
            # Validate even direct Python callers before admitting a durable business identity.
            from senior_contracts.imu_calibration import ImuCalibrationStartPayload

            ImuCalibrationStartPayload(job_id=job_id)
            try:
                with profile_lock(self.history.profile) as descriptor:
                    state = await asyncio.to_thread(self.history.read)
                    await asyncio.to_thread(reconcile, self.history, state)
                    if job_id in state["jobs"]:
                        return public_status(state["jobs"][job_id])
                    receipt = ImuCalibrationStatus(job_id=job_id, state="waiting")
                    state["jobs"][job_id] = {
                        "status": receipt.model_dump(mode="json"),
                        "prior_hash": digest(self.history.profile),
                    }
                    state["latest"] = job_id
                    await asyncio.to_thread(self.history.write, state)
                    try:
                        process = await asyncio.create_subprocess_exec(
                            *worker_command(self.config_path, job_id, descriptor),
                            pass_fds=(descriptor,),
                            stdout=asyncio.subprocess.DEVNULL,
                            stderr=asyncio.subprocess.DEVNULL,
                        )
                    except (OSError, ValueError):
                        result = ImuCalibrationStatus(
                            job_id=job_id, state="failed", reason="worker_failed"
                        )
                        state["jobs"][job_id]["status"] = result.model_dump(mode="json")
                        await asyncio.to_thread(self.history.write, state)
                        return result
                    self._workers[job_id] = process
                    watcher = asyncio.create_task(self._watch(job_id, process))
                    self._watchers.add(watcher)
                    watcher.add_done_callback(self._finished)
                    return receipt
            except CalibrationBusy:
                state = await asyncio.to_thread(self.history.read)
                if job_id in state["jobs"]:
                    return public_status(state["jobs"][job_id])
                latest = state["jobs"].get(state["latest"])
                if latest is not None and public_status(latest).state in ACTIVE:
                    return public_status(latest).model_copy(update={"reason": "busy"})
                return ImuCalibrationStatus(job_id=job_id, state="unknown", reason="busy")

    def _finished(self, task: asyncio.Task) -> None:
        self._watchers.discard(task)
        if not task.cancelled() and task.exception() is not None:
            LOGGER.error(
                "IMU worker reconciliation failed; query will retry reconciliation",
                exc_info=task.exception(),
            )

    async def _watch(self, job_id: str, process: asyncio.subprocess.Process) -> None:
        try:
            try:
                await asyncio.wait_for(process.wait(), timeout=WORKER_TIMEOUT_SECONDS)
            except asyncio.TimeoutError:
                process.terminate()
                try:
                    await asyncio.wait_for(process.wait(), timeout=2)
                except asyncio.TimeoutError:
                    process.kill()
                    await process.wait()
            await asyncio.to_thread(
                self._status,
                job_id,
                "service_interrupted" if self._closing else "worker_failed",
            )
        finally:
            self._workers.pop(job_id, None)

    async def close(self) -> None:
        """Service shutdown stops and reaps its workers; socket closure never calls this."""
        self._closing = True
        for process in tuple(self._workers.values()):
            if process.returncode is None:
                process.terminate()
                try:
                    await asyncio.wait_for(process.wait(), timeout=2)
                except asyncio.TimeoutError:
                    process.kill()
                    await process.wait()
        await asyncio.gather(*tuple(self._watchers), return_exceptions=True)


def worker(config_path: Path, job_id: str, descriptor: int) -> None:
    """Bound this worker even if its supervising service dies before it can reap us."""
    signal.signal(signal.SIGALRM, signal.SIG_DFL)
    signal.alarm(WORKER_TIMEOUT_SECONDS)
    try:
        _execute_worker(config_path, job_id, descriptor)
    finally:
        signal.alarm(0)


def _execute_worker(config_path: Path, job_id: str, descriptor: int) -> None:
    """Hold the inherited lock across sampling, save evidence and terminal state."""
    config = CaptureConfig.read(config_path)
    history = JobHistory(config.output_path, config.robot_id, config.raw_topic)
    locked = os.fstat(descriptor)
    stable = os.stat(str(history.profile) + ".lock")
    if (locked.st_dev, locked.st_ino) != (stable.st_dev, stable.st_ino):
        raise ValueError("worker lock does not match configured profile")
    state = history.read()
    job = state["jobs"][job_id]
    if public_status(job).state != "waiting":
        raise ValueError("worker was not admitted")
    job["status"] = ImuCalibrationStatus(job_id=job_id, state="sampling").model_dump(mode="json")
    history.write(state)
    try:
        record = capture(config, DURATION_SECONDS)
    except Exception:
        job["status"] = ImuCalibrationStatus(
            job_id=job_id, state="failed", reason="sampling_failed"
        ).model_dump(mode="json")
        history.write(state)
        return
    # Record exact intended bytes before crossing the profile replacement boundary.
    job["pending_record"] = asdict(record)
    job["pending_hash"] = hashlib.sha256(
        (json.dumps(asdict(record), allow_nan=False, indent=2) + "\n").encode()
    ).hexdigest()
    history.write(state)
    try:
        save_calibration(history.profile, record)
        sync_directory(history.profile.parent)
    except OSError:
        # If replace succeeded but directory fsync failed, leave prepared evidence for recovery.
        if digest(history.profile) == job["pending_hash"]:
            raise
        job["status"] = ImuCalibrationStatus(
            job_id=job_id, state="failed", reason="storage_failed"
        ).model_dump(mode="json")
        history.write(state)
        return
    job["status"] = ImuCalibrationStatus(
        job_id=job_id,
        state="saved",
        summary=ImuCalibrationSummary(
            sample_count=record.sample_count,
            bias_z_rad_s=record.bias_z_rad_s,
        ),
    ).model_dump(mode="json")
    history.write(state)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--job-id", required=True)
    parser.add_argument("--lock-fd", type=int, required=True)
    arguments = parser.parse_args()
    worker(arguments.config, arguments.job_id, arguments.lock_fd)
