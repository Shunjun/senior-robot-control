"""Service-owned calibration jobs and a controlled, independent ROS worker process."""

import argparse
import asyncio
import logging
import os
import signal
import sqlite3
import sys
from pathlib import Path

from senior_contracts.imu_calibration import ImuCalibrationStatus

from minimal_vehicle.imu_calibrate import CaptureConfig, capture
from minimal_vehicle.imu_job_storage import (
    CalibrationBusy,
    JobHistory,
    profile_lock,
)
from minimal_vehicle.imu_runtime import CalibrationApplication

DURATION_SECONDS = 10
WORKER_TIMEOUT_SECONDS = 25
ACTIVE = {"waiting", "sampling"}
LOGGER = logging.getLogger(__name__)


# 校验并提取允许对外返回的标定状态。
def public_status(job: dict) -> ImuCalibrationStatus:
    """Project only bounded public fields, excluding planned content and local paths."""
    return ImuCalibrationStatus.model_validate(job["status"])


# 在持锁期间将遗留的活动任务转入终态，仅在状态变化时写回。
def reconcile(history: JobHistory, state: dict, *, reason: str = "service_interrupted") -> None:
    """Resolve abandoned jobs under the profile lock without ever resampling."""
    changed = False
    for job in state["jobs"].values():
        current = public_status(job)
        if current.state not in ACTIVE:
            continue
        result = ImuCalibrationStatus(job_id=current.job_id, state="interrupted", reason=reason)
        job["status"] = result.model_dump(mode="json")
        changed = True
    if changed:
        history.write(state)


# 用服务端配置路径、任务编号和继承的锁描述符构造子进程参数。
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

    # 加载采样配置和任务历史，初始化启动互斥锁及进程跟踪集合。
    def __init__(
        self, config_path: Path, application: CalibrationApplication | None = None
    ) -> None:
        self.application = application
        self.config_path = config_path.resolve()
        config = CaptureConfig.read(self.config_path)
        config.prepare_database()
        self.history = JobHistory(config.output_path, config.robot_id, config.raw_topic)
        self.history.read()
        self._guard = asyncio.Lock()
        self._workers: dict[str, asyncio.subprocess.Process] = {}
        self._watchers: set[asyncio.Task] = set()
        self._closing = False

    # 尝试修复中断任务，查询指定或最新状态，并结合运行时确认判断是否已应用。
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
        if job is None:
            return ImuCalibrationStatus(job_id=selected, state="unknown")
        result = public_status(job)
        result.applied = (
            result.state == "saved"
            and self.application is not None
            and self.application.applied(job.get("calibration_id"))
        )
        return result

    # 在线程中查询状态，避免数据库操作阻塞事件循环。
    async def status(self, job_id: str | None = None) -> ImuCalibrationStatus:
        """Query one ID, or current/latest, with no job creation or automatic retry."""
        return await asyncio.to_thread(self._status, job_id)

    # 持锁去重并先保存等待状态，再启动继承锁的子进程，锁忙时返回已有状态或忙提示。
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
                        return self._status(job_id)
                    receipt = ImuCalibrationStatus(job_id=job_id, state="waiting")
                    state["jobs"][job_id] = {
                        "status": receipt.model_dump(mode="json"),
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
                    return self._status(job_id)
                latest = state["jobs"].get(state["latest"])
                if latest is not None and public_status(latest).state in ACTIVE:
                    return public_status(latest).model_copy(update={"reason": "busy"})
                return ImuCalibrationStatus(job_id=job_id, state="unknown", reason="busy")

    # 移除结束的监控任务并记录需要后续查询重试的异常。
    def _finished(self, task: asyncio.Task) -> None:
        self._watchers.discard(task)
        if not task.cancelled() and task.exception() is not None:
            LOGGER.error(
                "IMU worker reconciliation failed; query will retry reconciliation",
                exc_info=task.exception(),
            )

    # 限时等待并回收超时进程，核实终态后仅在服务仍运行时申请应用成功记录。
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
            result = await asyncio.to_thread(
                self._status,
                job_id,
                "service_interrupted" if self._closing else "worker_failed",
            )
            if result.state == "saved" and not self._closing and self.application is not None:
                state = self.history.read()
                self.application.select(state["jobs"][job_id]["calibration_id"])
        finally:
            self._workers.pop(job_id, None)

    # 停止并回收所有采样进程，等待监控任务处理完毕。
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


# 用进程闹钟限制独立采样时间，退出前解除闹钟。
def worker(config_path: Path, job_id: str, descriptor: int) -> None:
    """Bound this worker even if its supervising service dies before it can reap us."""
    signal.signal(signal.SIGALRM, signal.SIG_DFL)
    signal.alarm(WORKER_TIMEOUT_SECONDS)
    try:
        _execute_worker(config_path, job_id, descriptor)
    finally:
        signal.alarm(0)


# 持继承锁处理等待中的任务，将采样结果与成功状态一起保存或记录失败。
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
    try:
        history.complete(state, job_id, record)
    except (OSError, sqlite3.Error):
        state = history.read()
        state["jobs"][job_id]["status"] = ImuCalibrationStatus(
            job_id=job_id, state="failed", reason="storage_failed"
        ).model_dump(mode="json")
        history.write(state)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--job-id", required=True)
    parser.add_argument("--lock-fd", type=int, required=True)
    arguments = parser.parse_args()
    worker(arguments.config, arguments.job_id, arguments.lock_fd)
