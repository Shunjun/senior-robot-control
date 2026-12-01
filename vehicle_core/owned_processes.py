"""Linux birth identities and exact descendant cleanup, including separate sessions."""

import asyncio
import os
import signal
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

from senior_contracts.wire import RecoveryModuleId


class OwnedCleanupBlocked(RuntimeError):
    """The old resource lifetime cannot be proven retired."""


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
    raw = (directory / "stat").read_text()
    fields = raw[raw.rfind(")") + 1 :].split()
    return ProcessIdentity(
        pid,
        int(fields[19]),
        int(fields[1]),
        directory.stat().st_uid,
        fields[0] == "Z",
        int(fields[2]),
    )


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
                except FileNotFoundError:
                    continue
                if current.group == group and not current.zombie:
                    return True
    except (OSError, ValueError, IndexError):
        return True
    return False


class OwnedProcesses:
    """Register BEFORE releasing the spawn barrier; retain births after root exit.

    discover() must run while the registered parent is still alive. An unknown
    or re-used PID is never signaled. A lease stays held until every registered
    descendant (even one that called setsid) is proven gone.
    """

    def __init__(self, root: ProcessIdentity, *, run_id: str, lease: str) -> None:
        if root.uid != os.getuid():
            raise ValueError("foreign process owner")
        self.root, self.run_id, self.lease = root, run_id, lease
        self.members = {root.pid: root}

    def discover(self) -> None:
        rows: dict[int, ProcessIdentity] = {}
        for path in Path("/proc").iterdir():
            if path.name.isdigit():
                try:
                    row = identity(int(path.name))
                    rows[row.pid] = row
                except (OSError, ValueError, IndexError):
                    continue
        changed = True
        while changed:
            changed = False
            for row in rows.values():
                parent = self.members.get(row.parent)
                current = rows.get(row.parent)
                if (
                    row.pid not in self.members
                    and parent is not None
                    and current is not None
                    and parent.birth == current.birth
                    and row.uid == self.root.uid
                ):
                    self.members[row.pid] = row
                    changed = True

    def include(self, pid: int, birth: int, uid: int) -> None:
        try:
            current = identity(pid)
        except FileNotFoundError:
            return
        if current.birth != birth:
            return  # The registered lifetime has exited; never signal its reused PID.
        if current.uid != uid:
            raise OwnedCleanupBlocked("resource uid changed")
        self.members[pid] = current

    def remaining(self) -> list[ProcessIdentity]:
        result = []
        for expected in self.members.values():
            try:
                current = identity(expected.pid)
            except FileNotFoundError:
                continue
            if current.birth != expected.birth or current.uid != expected.uid:
                raise OwnedCleanupBlocked("ownership changed; cleanup unproven")
            if not current.zombie:
                result.append(current)
        return result

    def stop_blocking(self) -> None:
        """For standalone prefix owners; never called by a ROS callback."""
        self.discover()
        for number, timeout in ((signal.SIGINT, 1.5), (signal.SIGTERM, 1.5), (signal.SIGKILL, 2.0)):
            for row in reversed(self.remaining()):
                current = identity(row.pid)
                if current.birth != row.birth or current.uid != row.uid:
                    raise OwnedCleanupBlocked("ownership changed; cleanup unproven")
                try:
                    os.kill(row.pid, number)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if not self.remaining():
                    return
                time.sleep(0.02)
        raise OwnedCleanupBlocked("owned descendants remain; replacement refused")

    async def stop(self) -> None:
        self.discover()
        for number, timeout in ((signal.SIGINT, 1.5), (signal.SIGTERM, 1.5), (signal.SIGKILL, 2.0)):
            for row in reversed(self.remaining()):
                # Re-check directly before signaling; never signal by name/group guess.
                current = identity(row.pid)
                if current.birth != row.birth or current.uid != row.uid:
                    raise OwnedCleanupBlocked("ownership changed; cleanup unproven")
                try:
                    os.kill(row.pid, number)
                except ProcessLookupError:
                    pass
            deadline = asyncio.get_running_loop().time() + timeout
            while asyncio.get_running_loop().time() < deadline:
                if not self.remaining():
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
