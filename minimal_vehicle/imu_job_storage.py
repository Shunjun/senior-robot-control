"""Canonical profile locking and durable, device-bound calibration job history."""

import fcntl
import hashlib
import json
import os
import tempfile
from contextlib import contextmanager
from pathlib import Path


class CalibrationBusy(ValueError):
    """Another CLI or job worker owns the profile transaction."""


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


def sync_directory(path: Path) -> None:
    """Persist rename metadata before acknowledging a saved profile or job state."""
    descriptor = os.open(path, os.O_RDONLY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def digest(path: Path) -> str | None:
    """Return exact profile evidence, distinguishing an absent prior record."""
    try:
        return hashlib.sha256(path.read_bytes()).hexdigest()
    except FileNotFoundError:
        return None


class JobHistory:
    """Atomically replaced journal; callers serialize mutations with profile_lock."""

    def __init__(self, profile: Path, robot_id: str, source_topic: str) -> None:
        self.profile = profile.resolve()
        self.path = Path(str(self.profile) + ".jobs.json")
        self.robot_id, self.source_topic = robot_id, source_topic

    def read(self) -> dict:
        try:
            value = json.loads(self.path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return {
                "version": 1,
                "robot_id": self.robot_id,
                "source_topic": self.source_topic,
                "latest": None,
                "jobs": {},
            }
        if (value["version"], value["robot_id"], value["source_topic"]) != (
            1,
            self.robot_id,
            self.source_topic,
        ) or not isinstance(value["jobs"], dict):
            raise ValueError("IMU job history identity/format mismatch")
        return value

    def write(self, value: dict) -> None:
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", dir=self.path.parent, delete=False
            ) as stream:
                temporary = Path(stream.name)
                json.dump(value, stream, allow_nan=False, indent=2)
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
            sync_directory(self.path.parent)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
