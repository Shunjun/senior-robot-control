"""Canonical profile locking and durable, device-bound calibration job history."""

import fcntl
import os
import sqlite3
from contextlib import contextmanager
from pathlib import Path

from senior_contracts.imu_calibration import ImuCalibrationStatus, ImuCalibrationSummary

from minimal_vehicle.database import Database, now_us
from minimal_vehicle.imu_calibration import Calibration, insert_calibration


class CalibrationBusy(ValueError):
    """Another CLI or job worker owns the profile transaction."""


# 获取可由子进程继承的文件锁，离开时关闭本进程的描述符。
@contextmanager
def profile_lock(profile: Path):
    """Hold a stable inode; closing the last inherited descriptor releases the lock."""
    path = Path(str(profile.resolve()) + ".lock")
    descriptor = os.open(path, os.O_RDWR | os.O_CREAT, 0o600)
    try:
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise CalibrationBusy("IMU calibration busy") from exc
        yield descriptor
    finally:
        # Never unlink or explicitly unlock: a worker may share this open file description.
        os.close(descriptor)


# 核验历史版本、车辆话题及任务编号，写入状态、摘要和最新任务标记。
def write_jobs(
    db: sqlite3.Connection,
    value: dict,
    robot_id: str,
    source_topic: str,
    *,
    importing: bool = False,
) -> None:
    if (value["version"], value["robot_id"], value["source_topic"]) != (
        1,
        robot_id,
        source_topic,
    ) or not isinstance(value["jobs"], dict):
        raise ValueError("IMU job history identity/format mismatch")
    if value["latest"] is not None and value["latest"] not in value["jobs"]:
        raise ValueError("IMU latest job is missing")
    db.execute("UPDATE imu_calibration_jobs SET is_latest=0 WHERE robot_id=?", (robot_id,))
    # //Compatible: is_latest preserves the old JSON latest job identity; id retains
    # insertion order, while dictionary order is not measurement time.
    keys = [key for key in value["jobs"] if key != value["latest"]]
    if value["latest"] is not None:
        keys.append(value["latest"])
    for key in keys:
        job = value["jobs"][key]
        if (
            importing
            and db.execute(
                "SELECT 1 FROM imu_calibration_jobs WHERE robot_id=? AND job_id=?", (robot_id, key)
            ).fetchone()
        ):
            raise ValueError("legacy IMU job collides with existing job")
        status = ImuCalibrationStatus.model_validate(job["status"])
        if status.job_id != key:
            raise ValueError("IMU job ID mismatch")
        summary = status.summary
        calibration_id = None if importing else job.get("calibration_id")
        record = job.get("pending_record")
        if calibration_id is None and status.state == "saved" and record is not None:
            parsed = Calibration(**record)
            if (parsed.robot_id, parsed.source_topic) != (robot_id, source_topic):
                raise ValueError("IMU job calibration identity mismatch")
            if summary is None or (summary.sample_count, summary.bias_z_rad_s) != (
                parsed.sample_count,
                parsed.bias_z_rad_s,
            ):
                raise ValueError("IMU job calibration summary mismatch")
            calibration_id = insert_calibration(db, parsed)
            job["calibration_id"] = calibration_id
        db.execute(
            """INSERT INTO imu_calibration_jobs
               (robot_id, job_id, source_topic, state, reason, calibration_id,
                summary_sample_count, summary_bias_z_rad_s, is_latest)
               VALUES (?,?,?,?,?,?,?,?,?) ON CONFLICT(robot_id, job_id) DO UPDATE SET
               state=excluded.state, reason=excluded.reason,
               calibration_id=excluded.calibration_id,
               summary_sample_count=excluded.summary_sample_count,
               summary_bias_z_rad_s=excluded.summary_bias_z_rad_s,
               is_latest=excluded.is_latest""",
            (
                robot_id,
                key,
                source_topic,
                status.state,
                status.reason,
                calibration_id,
                summary.sample_count if summary else None,
                summary.bias_z_rad_s if summary else None,
                key == value["latest"],
            ),
        )


class JobHistory:
    """Device-bound jobs; sampling uses the file lock, completion one short SQL commit."""

    # 绑定标定数据库、车辆和原始 IMU 话题。
    def __init__(self, profile: Path, robot_id: str, source_topic: str) -> None:
        self.profile = profile.resolve()
        self.database = Database(self.profile)
        self.robot_id, self.source_topic = robot_id, source_topic

    # 从数据库行重建任务字典及最新编号，检查话题一致性。
    def read(self) -> dict:
        state = {
            "version": 1,
            "robot_id": self.robot_id,
            "source_topic": self.source_topic,
            "latest": None,
            "jobs": {},
        }
        with self.database.connect() as db:
            for key, topic, status, reason, calibration, count, bias, latest in db.execute(
                """SELECT job_id,source_topic,state,reason,calibration_id,summary_sample_count,
                          summary_bias_z_rad_s,is_latest FROM imu_calibration_jobs
                   WHERE robot_id=? ORDER BY id""",
                (self.robot_id,),
            ):
                if topic != self.source_topic:
                    raise ValueError("IMU job history identity/format mismatch")
                summary = (
                    ImuCalibrationSummary(sample_count=count, bias_z_rad_s=bias)
                    if count is not None
                    else None
                )
                result = ImuCalibrationStatus(
                    job_id=key,
                    state=status,
                    reason=reason,
                    summary=summary,
                    applied=False,
                )
                state["jobs"][key] = {
                    "status": result.model_dump(mode="json"),
                    "calibration_id": calibration,
                }
                if latest:
                    state["latest"] = key
        return state

    # 在单个写事务中保存任务历史。
    def write(self, value: dict) -> None:
        with self.database.connect(write=True) as db:
            write_jobs(db, value, self.robot_id, self.source_topic)

    # 核对设备身份，将标定记录和关联任务状态一并提交。
    def complete(self, value: dict, job_id: str, record: Calibration) -> None:
        if (record.robot_id, record.source_topic) != (self.robot_id, self.source_topic):
            raise ValueError("IMU calibration identity mismatch")
        with self.database.connect(write=True) as db:
            calibration_id = insert_calibration(db, record, now_us())
            value["jobs"][job_id] = {
                "calibration_id": calibration_id,
                "status": ImuCalibrationStatus(
                    job_id=job_id,
                    state="saved",
                    summary=ImuCalibrationSummary(
                        sample_count=record.sample_count, bias_z_rad_s=record.bias_z_rad_s
                    ),
                ).model_dump(mode="json"),
            }
            write_jobs(db, value, self.robot_id, self.source_topic)
