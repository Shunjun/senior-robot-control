"""One process discovery feed for the current Linux service run."""

import asyncio
import json
import os
import stat
import time
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Protocol

from vehicle_core import owned_processes
from vehicle_core.owned_processes import ProcessIdentity

SNAPSHOT_PATH = "SENIOR_PROCESS_SNAPSHOT"
SHM = Path("/dev/shm")
DIRECTORY_PREFIX = "senior-processes-"
SNAPSHOT_NAME = "processes"
_INTERVAL = 0.05
_MAX_AGE_NS = 250_000_000
_MAX_ROWS = 4096
_MAX_BYTES = 512 * 1024
_SCHEMA = 1

Birth = tuple[int, int]


def _birth(row: ProcessIdentity) -> Birth:
    return row.pid, row.birth


@dataclass(frozen=True)
class ProcessSnapshot:
    run_id: str
    sampled_at: int
    last_gap: int
    children: dict[Birth, list[ProcessIdentity]]

    def fresh(self) -> bool:
        return 0 <= time.monotonic_ns() - self.sampled_at <= _MAX_AGE_NS


class ProcessSnapshotSource(Protocol):
    def read(self) -> ProcessSnapshot | None: ...


class ProcessSnapshotCollector:
    def __init__(self, root: ProcessIdentity, run_id: str, path: Path | None) -> None:
        self._root = root
        self._run_id = run_id
        self._path = path
        self._current: ProcessSnapshot | None = None
        self._last_gap = 0
        self._lineage: dict[Birth, tuple[Birth, ProcessIdentity]] = {}

    def read(self) -> ProcessSnapshot | None:
        current = self._current
        return current if current is not None and current.fresh() else None

    async def run(self, stopping: asyncio.Event) -> None:
        while not stopping.is_set():
            await asyncio.to_thread(self.collect)
            try:
                await asyncio.wait_for(stopping.wait(), _INTERVAL)
            except asyncio.TimeoutError:
                pass

    def collect(self) -> None:
        sampled_at = time.monotonic_ns()
        if self._current is not None and not self._current.fresh():
            self._last_gap = sampled_at
        try:
            rows = owned_processes.collect_process_table(strict=True)
            current_root = rows.get(self._root.pid)
            if (
                current_root is None
                or current_root.birth != self._root.birth
                or current_root.uid != self._root.uid
            ):
                raise ValueError("process snapshot root changed")
            lineage = self._collect_lineage(rows)
        except (OSError, ValueError, IndexError):
            self._last_gap = sampled_at
            self._current = None
            if self._path is not None:
                try:
                    self._path.unlink(missing_ok=True)
                except OSError:
                    # Any prior publication expires independently in the readers.
                    pass
            return

        children: dict[Birth, list[ProcessIdentity]] = {}
        for parent, child in lineage.values():
            children.setdefault(parent, []).append(child)
        self._lineage = lineage
        self._current = ProcessSnapshot(self._run_id, sampled_at, self._last_gap, children)
        if self._path is not None:
            self._publish(self._path, sampled_at, lineage)

    def _collect_lineage(
        self, rows: dict[int, ProcessIdentity]
    ) -> dict[Birth, tuple[Birth, ProcessIdentity]]:
        root = _birth(self._root)
        active = {_birth(row): row for row in rows.values() if row.uid == self._root.uid}
        observed: dict[Birth, list[ProcessIdentity]] = {}
        for row in active.values():
            parent = rows.get(row.parent)
            if parent is not None and parent.uid == row.uid and parent.birth <= row.birth:
                observed.setdefault(_birth(parent), []).append(row)

        links = self._lineage.copy()
        # A previously observed child can still introduce descendants after reparenting.
        pending = [root, *(key for key in active if key in links)]
        while pending:
            parent_key = pending.pop()
            for child in observed.get(parent_key, ()):
                key = _birth(child)
                if key != root and key not in links:
                    links[key] = parent_key, child
                    pending.append(key)

        retained: dict[Birth, tuple[Birth, ProcessIdentity]] = {}
        for key in active:
            while key in links and key not in retained:
                if len(retained) == _MAX_ROWS:
                    raise ValueError("process snapshot lineage capacity exceeded")
                parent_key, original = links[key]
                current = active.get(key)
                if current is not None and current != original:
                    original = replace(current, parent=original.parent)
                retained[key] = parent_key, original
                key = parent_key
        return retained

    def _publish(
        self, path: Path, sampled_at: int, lineage: dict[Birth, tuple[Birth, ProcessIdentity]]
    ) -> None:
        temporary = path.with_suffix(".tmp")
        try:
            payload = json.dumps(
                [
                    _SCHEMA,
                    self._run_id,
                    sampled_at,
                    self._last_gap,
                    [
                        (row.pid, row.birth, parent_pid, parent_birth, row.group, row.zombie)
                        for (parent_pid, parent_birth), row in lineage.values()
                    ],
                ],
                separators=(",", ":"),
            )
            with open(temporary, "w", opener=_private_write) as handle:
                handle.write(payload)
            temporary.replace(path)
        except OSError:
            # The last complete file expires if the publisher cannot update it.
            pass


def _private_write(path: str, flags: int) -> int:
    return os.open(path, flags | os.O_NOFOLLOW, 0o600)


class ProcessSnapshotReader:
    def __init__(self, run_id: str, path: Path | None) -> None:
        self._run_id, self._path = run_id, path
        self._version: tuple[int, int, int] | None = None
        self._sampled_at = 0
        self._snapshot: ProcessSnapshot | None = None

    @classmethod
    def from_environment(cls, run_id: str) -> "ProcessSnapshotReader | None":
        configured = os.environ.get(SNAPSHOT_PATH)
        if configured is None:
            # //Compatible: standalone or older launchers have no shared source.
            return None
        path = Path(configured)
        if (
            path.name != SNAPSHOT_NAME
            or path.parent.parent != SHM
            or not path.parent.name.startswith(DIRECTORY_PREFIX)
        ):
            return cls(run_id, None)
        try:
            metadata = path.parent.lstat()
            if (
                not stat.S_ISDIR(metadata.st_mode)
                or stat.S_IMODE(metadata.st_mode) != 0o700
                or metadata.st_uid != os.getuid()
            ):
                return cls(run_id, None)
        except OSError:
            return cls(run_id, None)
        return cls(run_id, path)

    def read(self) -> ProcessSnapshot | None:
        if self._path is None:
            return None
        try:
            fd = os.open(self._path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
            with os.fdopen(fd, "rb") as handle:
                metadata = os.fstat(fd)
                if (
                    not stat.S_ISREG(metadata.st_mode)
                    or stat.S_IMODE(metadata.st_mode) != 0o600
                    or metadata.st_uid != os.getuid()
                    or metadata.st_size > _MAX_BYTES
                ):
                    return None
                version = metadata.st_ino, metadata.st_mtime_ns, metadata.st_size
                if version != self._version:
                    self._version = version
                    self._snapshot = None
                    decoded = self._decode(json.loads(handle.read(_MAX_BYTES + 1)))
                    if decoded is not None and decoded.fresh():
                        self._snapshot = decoded
                        self._sampled_at = decoded.sampled_at
        except (OSError, ValueError, RecursionError):
            return None
        current = self._snapshot
        return current if current is not None and current.fresh() else None

    def _decode(self, packet: object) -> ProcessSnapshot | None:
        if not isinstance(packet, list) or len(packet) != 5:
            return None
        schema, run_id, sampled_at, last_gap, rows = packet
        if (
            schema != _SCHEMA
            or run_id != self._run_id
            or type(sampled_at) is not int
            or type(last_gap) is not int
            or not 0 <= last_gap <= sampled_at
            or not isinstance(rows, list)
            or len(rows) > _MAX_ROWS
        ):
            return None
        # A new publisher is unique to this run directory; reject replayed older samples.
        if sampled_at <= self._sampled_at:
            return None
        uid = os.getuid()
        children: dict[Birth, list[ProcessIdentity]] = {}
        for values in rows:
            if (
                not isinstance(values, list)
                or len(values) != 6
                or any(type(value) is not int or value < 0 for value in values[:5])
                or type(values[5]) is not bool
            ):
                return None
            pid, birth, parent, parent_birth, group, zombie = values
            if min(pid, parent, birth, parent_birth) <= 0 or parent_birth > birth or pid == parent:
                return None
            children.setdefault((parent, parent_birth), []).append(
                ProcessIdentity(pid, birth, parent, uid, zombie, group)
            )
        return ProcessSnapshot(run_id, sampled_at, last_gap, children)
