"""Linux birth identities and exact descendant cleanup, including separate sessions."""

import asyncio
import os
import signal
import sys
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Protocol

from senior_contracts.wire import RecoveryModuleId

if TYPE_CHECKING:
    from vehicle_core.process_snapshot import ProcessSnapshotSource

_MAX_DISCOVERED_MEMBERS = 4096


class OwnedCleanupBlocked(RuntimeError):
    """The old resource lifetime cannot be proven retired."""


class ProcessDiscoveryUnproven(OwnedCleanupBlocked):
    """A snapshot outage left a gap in descendant discovery."""


@dataclass(frozen=True)
class ProcessIdentity:
    pid: int
    birth: int
    parent: int
    uid: int
    zombie: bool = False
    group: int = 0


def identity(pid: int, *, proc: Path = Path("/proc")) -> ProcessIdentity:
    directory = proc / str(pid)
    raw = (directory / "stat").read_bytes()
    fields = raw[raw.rfind(b")") + 1 :].split()
    return ProcessIdentity(
        pid,
        int(fields[19]),
        int(fields[1]),
        directory.stat().st_uid,
        fields[0] == b"Z",
        int(fields[2]),
    )


def collect_process_table(*, strict: bool = False) -> dict[int, ProcessIdentity]:
    rows = {}
    own_uid = os.getuid()
    for path in Path("/proc").iterdir():
        if path.name.isdigit():
            try:
                if strict and path.stat().st_uid != own_uid:
                    continue
                row = identity(int(path.name))
            except (FileNotFoundError, ProcessLookupError):
                continue
            except (OSError, ValueError, IndexError):
                if strict:
                    raise
                # //Compatible: standalone discovery retains its best-effort scan.
                continue
            rows[row.pid] = row
    return rows


def descendant(pid: int, ancestor: int) -> bool:
    visited: set[int] = set()
    while pid > 1 and pid not in visited:
        if pid == ancestor:
            return True
        visited.add(pid)
        try:
            pid = identity(pid).parent
        except (OSError, ValueError, IndexError):
            return False
    return False


def group_active(group: int) -> bool:
    try:
        os.killpg(group, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    try:
        for path in Path("/proc").iterdir():
            if path.name.isdigit():
                try:
                    current = identity(int(path.name))
                except (FileNotFoundError, ProcessLookupError):
                    continue
                if current.group == group and not current.zombie:
                    return True
    except (OSError, ValueError, IndexError):
        return True
    return False


class OwnedProcesses:
    """Register BEFORE releasing the spawn barrier; retain births after root exit.

    Discovery needs an observation of the original parent chain. A shared
    source retains that chain even if the owner reads it after reparenting.
    Unknown or re-used PIDs are never signaled.
    """

    def __init__(
        self,
        root: ProcessIdentity,
        *,
        run_id: str,
        lease: str,
        source: "ProcessSnapshotSource | None" = None,
    ) -> None:
        if root.uid != os.getuid():
            raise ValueError("foreign process owner")
        self.root, self.run_id, self.lease = root, run_id, lease
        self.source = source
        self.members = {(root.pid, root.birth): root}
        self._started = time.monotonic_ns()
        self._sampled_at = 0
        self._cleanup_rescanned = False
        self._limit_reached = False

    def discover(self) -> bool:
        if self.source is None:
            # //Compatible: independently launched owners have no shared source.
            self._discover_live()
            return True
        snapshot = self.source.read()
        if snapshot is None or snapshot.run_id != self.run_id:
            return False
        if snapshot.sampled_at > self._sampled_at:
            self._include_descendants(snapshot.children)
            self._sampled_at = snapshot.sampled_at
        return not self._limit_reached and snapshot.last_gap < self._started

    def _discover_live(self) -> None:
        rows = collect_process_table()
        children: dict[tuple[int, int], list[ProcessIdentity]] = {}
        for row in rows.values():
            parent = rows.get(row.parent)
            if parent is not None and parent.birth <= row.birth and parent.uid == row.uid:
                children.setdefault((parent.pid, parent.birth), []).append(row)
        self._include_descendants(children)

    def _include_descendants(self, children: dict[tuple[int, int], list[ProcessIdentity]]) -> None:
        pending = list(self.members)
        while pending:
            for row in children.get(pending.pop(), ()):
                key = (row.pid, row.birth)
                if key not in self.members and row.uid == self.root.uid:
                    if self.source is not None and len(self.members) >= _MAX_DISCOVERED_MEMBERS:
                        self._limit_reached = True
                        return
                    self.members[key] = row
                    pending.append(key)

    def include(self, pid: int, birth: int, uid: int) -> None:
        try:
            current = identity(pid)
        except (FileNotFoundError, ProcessLookupError):
            return
        if current.birth != birth:
            return  # The registered lifetime has exited; never signal its reused PID.
        if current.uid != uid:
            raise OwnedCleanupBlocked("resource uid changed")
        if (pid, birth) not in self.members:
            self.members[pid, birth] = current
            self._sampled_at = 0

    def remaining(self) -> list[ProcessIdentity]:
        result = []
        for expected in self.members.values():
            try:
                current = identity(expected.pid)
            except (FileNotFoundError, ProcessLookupError):
                continue
            if current.birth != expected.birth or current.uid != expected.uid:
                raise OwnedCleanupBlocked("ownership changed; cleanup unproven")
            if not current.zombie:
                result.append(current)
        return result

    @staticmethod
    def _signal_if_current(row: ProcessIdentity, number: int) -> None:
        # The process may exit after remaining() discovers it.
        try:
            current = identity(row.pid)
        except (FileNotFoundError, ProcessLookupError):
            return
        if current.birth != row.birth or current.uid != row.uid:
            raise OwnedCleanupBlocked("ownership changed; cleanup unproven")
        try:
            os.kill(row.pid, number)
        except ProcessLookupError:
            return

    def _rescan_for_cleanup(self) -> None:
        # //Compatible: one live sweep on cleanup when the managed source is
        # unavailable. It can extend known ownership but cannot restore lost lineage.
        if self._cleanup_rescanned:
            return
        self._cleanup_rescanned = True
        try:
            self._discover_live()
        except OSError:
            pass

    def _cleanup_complete(self, discovery_proven: bool, stopping_at: int) -> bool:
        if self.remaining():
            return False
        if self.source is not None:
            if not self.discover() or not discovery_proven:
                raise ProcessDiscoveryUnproven("process snapshot unavailable; cleanup unproven")
            return self._sampled_at >= stopping_at and not self.remaining()
        return True

    def stop_blocking(self) -> None:
        """Stop a synchronous owner; never called by a ROS callback."""
        stopping_at = time.monotonic_ns()
        discovery_proven = self.discover() or self.source is None
        if not discovery_proven:
            self._rescan_for_cleanup()
        for number, timeout in ((signal.SIGINT, 1.5), (signal.SIGTERM, 1.5), (signal.SIGKILL, 2.0)):
            for row in reversed(self.remaining()):
                self._signal_if_current(row, number)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if self._cleanup_complete(discovery_proven, stopping_at):
                    return
                time.sleep(0.02)
        raise OwnedCleanupBlocked("owned descendants remain; replacement refused")

    async def stop(self) -> None:
        stopping_at = time.monotonic_ns()
        discovery_proven = self.discover() or self.source is None
        if not discovery_proven:
            await asyncio.to_thread(self._rescan_for_cleanup)
        for number, timeout in ((signal.SIGINT, 1.5), (signal.SIGTERM, 1.5), (signal.SIGKILL, 2.0)):
            for row in reversed(self.remaining()):
                self._signal_if_current(row, number)
            deadline = asyncio.get_running_loop().time() + timeout
            while asyncio.get_running_loop().time() < deadline:
                if self._cleanup_complete(discovery_proven, stopping_at):
                    return
                await asyncio.sleep(0.02)
        raise OwnedCleanupBlocked("owned descendants remain; replacement refused")


class ResourceRegistrar(Protocol):
    def register_resource(
        self, module: RecoveryModuleId, pid: int, birth: int, uid: int, group: int
    ) -> None: ...
    def release_resources(self, module: RecoveryModuleId) -> None: ...


RELEASE_FD = "SENIOR_OWNER_RELEASE_FD"


async def spawn_registered(
    command: list[str],
    environment: dict[str, str],
    *,
    module: RecoveryModuleId,
    registrar: ResourceRegistrar,
    pass_fds: tuple[int, ...] = (),
    on_registered: Callable[[ProcessIdentity], None] | None = None,
) -> asyncio.subprocess.Process:
    """Persist the Linux birth/lease before releasing a child to exec hardware code."""
    if sys.platform != "linux":
        # //Compatible: portable process fixtures retain their original injected spawn boundary.
        return await asyncio.create_subprocess_exec(
            *command, env=environment, start_new_session=True, pass_fds=pass_fds
        )
    from vehicle_core.launch_recovery import owner_command

    reader, writer = os.pipe()
    child = None
    registration: asyncio.Task[None] | None = None
    try:
        child = await asyncio.create_subprocess_exec(
            *owner_command(command),
            env={**environment, RELEASE_FD: str(reader)},
            start_new_session=True,
            pass_fds=(reader, *pass_fds),
        )
        os.close(reader)
        reader = -1
        proof = identity(child.pid)
        registration = asyncio.create_task(
            asyncio.to_thread(
                registrar.register_resource, module, proof.pid, proof.birth, proof.uid, child.pid
            )
        )
        await asyncio.shield(registration)
        if on_registered is not None:
            on_registered(proof)
        os.write(writer, b"1")
        return child
    except BaseException:
        os.close(writer)
        writer = -1
        if registration is not None:
            await asyncio.gather(registration, return_exceptions=True)
        if child is not None:
            try:
                await asyncio.wait_for(child.wait(), 12)
            except asyncio.TimeoutError as exc:
                raise OwnedCleanupBlocked("unreleased owner bootstrap remains alive") from exc
            await asyncio.to_thread(registrar.release_resources, module)
        raise
    finally:
        if reader >= 0:
            os.close(reader)
        if writer >= 0:
            os.close(writer)
