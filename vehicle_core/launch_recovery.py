"""Private launch prefix: replace an abnormally exited node after group cleanup.

The original command and its standard streams are inherited unchanged. Each
boundary has one retry owner; private lifecycle groups use public LaunchService
Shutdown, never an outer leaf-prefix loop or an additional launch respawn.
"""

import asyncio
import importlib
import json
import logging
import os
import select
import shlex
import signal
import subprocess
import sys
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, TypedDict

from senior_contracts.wire import RecoveryModuleId

from vehicle_core.owned_processes import RELEASE_FD, OwnedCleanupBlocked, OwnedProcesses, identity
from vehicle_core.process_resources import child_lifetime
from vehicle_core.process_snapshot import ProcessSnapshotReader
from vehicle_core.recovery_transport import (
    SERVICE_PATH,
    SERVICE_RUN,
    RecoveryProviderClient,
    ResourceProof,
)

_LOG = logging.getLogger(__name__)
_RETRY_DELAY = 2.0
_MODULE = "vehicle_core.launch_recovery"


def restart_prefix() -> str:
    """Use the launch interpreter and sourced Python environment, without PATH lookup."""
    return shlex.join([sys.executable, "-m", __name__, "--"])


def _group_exists(pid: int) -> bool:
    try:
        os.killpg(pid, 0)
    except ProcessLookupError:
        return False
    return True


def _clean_group(process: subprocess.Popen[bytes], stop_signal: int) -> None:
    """Reap the leader and wait for every group member, within the helper deadline."""
    for number, timeout in ((stop_signal, 1.5), (signal.SIGTERM, 1.5), (signal.SIGKILL, 2.0)):
        process.poll()
        try:
            os.killpg(process.pid, number)
        except ProcessLookupError:
            process.wait()
            return
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            process.poll()
            if not _group_exists(process.pid):
                process.wait()
                return
            time.sleep(0.02)
    raise RuntimeError(f"old process group {process.pid} still exists; replacement refused")


def run_node(
    command: list[str],
    *,
    health_check: Callable[[int], str | None] | None = None,
    module_id: RecoveryModuleId | None = None,
) -> int:
    """One retry owner; explicit health failures also retry after complete group cleanup."""
    if not command:
        raise ValueError("launch recovery requires a node command")
    parent_pid = os.getppid()
    stopping = threading.Event()
    stop_signal: int = signal.SIGINT

    def stop(number: int, _frame: object) -> None:
        nonlocal stop_signal
        stop_signal = number
        stopping.set()

    previous = {number: signal.signal(number, stop) for number in (signal.SIGINT, signal.SIGTERM)}
    process = None
    owned = None
    attempt = 0
    managed = bool(os.environ.get(SERVICE_PATH) and os.environ.get(SERVICE_RUN))
    # //Compatible: a legacy direct vendor launch gets one attempt, never a hidden retry loop.
    recovery = RecoveryProviderClient(module_id) if module_id is not None and managed else None
    single_attempt = (module_id is not None and not managed) or (
        module_id is None
        and os.environ.get("SENIOR_RECOVERY_BOUNDARY") in {"camera", "motion_stack"}
    )
    parent_modules: dict[str, RecoveryModuleId] = {
        "motion_stack": "motion_stack",
        "adapter": "adapter",
        "camera_capture": "camera_capture",
        "camera_jpeg": "camera_jpeg",
        "camera_depth_compressed": "camera_depth_compressed",
    }
    parent_module = parent_modules.get(os.environ.get("SENIOR_RECOVERY_RESOURCE_MODULE", ""))
    resource_client = recovery or (
        RecoveryProviderClient(parent_module) if managed and parent_module is not None else None
    )
    run_id = os.environ.get(SERVICE_RUN, "managed")
    snapshots = ProcessSnapshotReader.from_environment(run_id) if managed else None
    # A leaf inherited from the adapter/map owner only registers resources;
    # it must never introduce a second retry loop below that owner.
    single_attempt = single_attempt or (managed and module_id is None and parent_module is not None)

    def release_resource() -> bool:
        if recovery is None:
            return True
        future = recovery.submit("release", cleanup_proven=True)
        return future is not None and future.result().ok

    def permission() -> bool:
        if recovery is None:
            return True
        while not stopping.is_set():
            future = recovery.submit("attempt")
            if future is not None:
                reply = future.result()
                if reply.ok and reply.permit is not None and reply.permit.allowed:
                    return not stopping.is_set()
            stopping.wait(0.2)
        return False

    try:
        # Reuse the existing Linux parent-death safeguard: a dead launch owner
        # cancels this prefix and cleans its node instead of leaving a retry loop.
        child_lifetime(parent_pid)
        while not stopping.is_set():
            if not permission() or stopping.is_set():
                break
            environment = dict(os.environ)
            # The marker belongs to this owner, not to a recovered ancestor.
            environment.pop("SENIOR_LAUNCH_RECOVERED", None)
            if attempt:
                environment["SENIOR_LAUNCH_RECOVERED"] = "1"
            if stopping.is_set():
                break
            reader = writer = -1
            launch_command = command
            if resource_client is not None and sys.platform == "linux":
                reader, writer = os.pipe()
                environment[RELEASE_FD] = str(reader)
                launch_command = owner_command(command)
            try:
                process = subprocess.Popen(
                    launch_command,
                    env=environment,
                    start_new_session=True,
                    pass_fds=(reader,) if reader >= 0 else (),
                )
            except OSError:
                if writer >= 0:
                    os.close(writer)
                if recovery is None:
                    raise
                recovery.failure("driver spawn failed", cleanup_proven=True)
                continue
            finally:
                if reader >= 0:
                    os.close(reader)
                    reader = -1
            owned = None
            if (resource_client is not None or single_attempt) and sys.platform == "linux":
                try:
                    owned = OwnedProcesses(
                        identity(process.pid),
                        run_id=run_id,
                        lease=module_id or "managed_leaf",
                        source=snapshots,
                    )
                except (OSError, ValueError, IndexError) as exc:
                    if recovery is not None:
                        recovery.failure("owner birth unproven", cleanup_proven=False)
                    process = None  # Unknown resources are never signaled by a guessed PGID.
                    raise OwnedCleanupBlocked("driver owner birth unproven") from exc
            if writer >= 0:
                assert owned is not None and resource_client is not None
                proof = owned.root
                future = resource_client.submit(
                    "resource" if recovery is not None else "owned",
                    resource=ResourceProof(pid=proof.pid, birth=proof.birth, group=proof.pid),
                )
                registered = future is not None and future.result().ok
                if not registered or stopping.is_set():
                    os.close(writer)
                    writer = -1
                    owned.stop_blocking()
                    process.wait()
                    process = None
                    if recovery is not None:
                        cleanup = release_resource()
                        recovery.failure("resource registration", cleanup_proven=cleanup)
                    if single_attempt or stopping.is_set():
                        return 1 if not registered else 0
                    continue
                os.write(writer, b"1")
                os.close(writer)
                writer = -1
            attempt += 1
            _LOG.info("started pid=%s attempt=%s", process.pid, attempt)
            # A cancellation between the pre-spawn check and Popen must clean
            # the just-created group without handing it to another retry.
            forced_restart = False
            next_health_check = 0.0
            next_progress_check = 0.0
            poll = None
            while process.poll() is None and not stopping.wait(0.05):
                if owned is not None:
                    owned.discover()
                if poll is not None and poll.done():
                    reply = poll.result()
                    poll = None
                    if (
                        reply.ok
                        and reply.probe_failed
                        and process.poll() is None
                        and not stopping.is_set()
                    ):
                        forced_restart = True
                        _LOG.warning("target service did not respond")
                        break
                if (
                    recovery is not None
                    and poll is None
                    and time.monotonic() >= next_progress_check
                ):
                    next_progress_check = time.monotonic() + 1
                    poll = recovery.submit("poll")
                if health_check is not None and time.monotonic() >= next_health_check:
                    next_health_check = time.monotonic() + 1.0
                    reason = health_check(process.pid)
                    if reason:
                        forced_restart = True
                        _LOG.warning("recovering pid=%s: %s", process.pid, reason)
                        break
            returncode = process.poll()
            if returncode is not None:
                _LOG.info(
                    "exited pid=%s returncode=%s attempt=%s", process.pid, returncode, attempt
                )
            finished = process
            process = None
            try:
                if owned is not None:
                    owned.stop_blocking()
                    finished.wait()
                    owned = None
                else:
                    _clean_group(finished, stop_signal)
            except RuntimeError:
                if recovery is not None:
                    future = recovery.submit("failed", reason="cleanup unproven")
                    if future is not None:
                        future.result()
                raise
            if recovery is not None and not stopping.is_set():
                if poll is not None:
                    # Reap the finished child first, then free the single IPC slot
                    # before writing cleanup proof. Ignore the obsolete probe result.
                    poll.result()
                cleanup = release_resource()
                if not cleanup and not stopping.is_set():
                    _LOG.warning("resource release unconfirmed; making final confirmation")
                    cleanup = release_resource()
                future = recovery.submit(
                    "failed",
                    reason="service did not respond"
                    if forced_restart and returncode is None
                    else "driver exited",
                    cleanup_proven=cleanup,
                )
                if future is not None:
                    future.result()
            # //Compatible: an unmanaged clean exit remains intentional. A managed
            # driver quits its recovery loop only after the owner requests stop.
            if stopping.is_set() or (recovery is None and returncode == 0 and not forced_restart):
                return 0
            if single_attempt:
                return returncode if returncode not in (None, 0) else 1
            if stopping.wait(_RETRY_DELAY):
                return 0
        return 0
    finally:
        try:
            if process is not None:
                if owned is not None:
                    owned.stop_blocking()
                    process.wait()
                else:
                    _clean_group(process, stop_signal)
        finally:
            if resource_client is not None and resource_client is not recovery:
                resource_client.close()
            if recovery is not None:
                recovery.close()
            for number, handler in previous.items():
                signal.signal(number, handler)


class LifecyclePacket(TypedDict):
    launch: str
    arguments: dict[str, str]
    parent_pid: int


@dataclass(frozen=True)
class LifecycleLaunch:
    launch: str
    arguments: dict[str, str]
    parent_pid: int

    def json_value(self) -> LifecyclePacket:
        return LifecyclePacket(
            launch=self.launch, arguments=self.arguments, parent_pid=self.parent_pid
        )

    @classmethod
    def from_json(cls, payload: str) -> "LifecycleLaunch":
        value: object = json.loads(payload)
        if not isinstance(value, dict):
            raise ValueError("invalid lifecycle launch packet")
        launch, arguments, parent = (
            value.get("launch"),
            value.get("arguments"),
            value.get("parent_pid"),
        )
        if (
            not isinstance(launch, str)
            or not isinstance(arguments, dict)
            or type(parent) is not int
        ):
            raise ValueError("invalid lifecycle launch packet")
        decoded: dict[str, str] = {}
        for key, item in arguments.items():
            if not isinstance(key, str) or not isinstance(item, str):
                raise ValueError("invalid lifecycle launch argument")
            decoded[key] = item
        return cls(launch=launch, arguments=decoded, parent_pid=parent)


def lifecycle_group_command(filename: str, arguments: dict[str, str]) -> list[str]:
    """Private Nav2/localization launch boundary; never a user CLI entry point."""
    packet = LifecycleLaunch(launch=filename, arguments=arguments, parent_pid=os.getpid())
    return [
        sys.executable,
        "-m",
        _MODULE,
        "--lifecycle-group",
        json.dumps(packet.json_value()),
    ]


def lifecycle_owner_prefix() -> str:
    """Exec one launch member in its own cleanup group, without a retry loop."""
    return shlex.join(owner_command([]))


def owner_command(command: list[str]) -> list[str]:
    """Private exec bootstrap, bound to this exact spawning parent; never retries."""
    return [sys.executable, "-m", _MODULE, "--owner", str(os.getpid()), "--", *command]


def _exec_owner(command: list[str], parent_pid: int) -> None:
    # Capture the expected parent in the spawner, before creating this child.
    # Reading getppid here could bind an already orphaned child to PID 1.
    child_lifetime(parent_pid)
    # //Compatible: keep a launch child that already has its own process group.
    if os.getpgrp() != os.getpid():
        os.setsid()
    release = os.environ.pop(RELEASE_FD, None)
    if release is not None:
        descriptor = int(release)
        try:
            ready, _, _ = select.select([descriptor], [], [], 10)
            if not ready or os.read(descriptor, 1) != b"1":
                raise SystemExit(1)
        finally:
            os.close(descriptor)
    # //Compatible: restore optional POSIX ignored signals as subprocess does.
    for name in ("SIGPIPE", "SIGXFZ", "SIGXFSZ"):
        number = getattr(signal, name, None)
        if number is not None:
            signal.signal(number, signal.SIG_DFL)
    os.execvpe(command[0], command, dict(os.environ))


class _LifecycleGroup:
    """One retry owner for all members of an existing Nav2/localization launch."""

    def __init__(self, stop: Any) -> None:
        self.stop = stop
        self.members: set[Any] = set()
        self.owner_groups: set[int] = set()
        self.failed = self.normal = self.unsafe = False

    def bind(self, members: list[Any]) -> list[Any]:
        self.members.update(members)
        return members

    def setup(self, context: Any) -> list[Any]:
        # Humble's default SIGTERM cancels the loop. Both stop signals instead
        # request public Shutdown and wait for all native members and cleanup.
        for number in (signal.SIGINT, signal.SIGTERM):
            context.asyncio_loop.add_signal_handler(number, self.stop)
        return []

    def started(self, event: Any, context: Any) -> list[Any]:
        if event.action in self.members:
            self.owner_groups.add(event.pid)
        return []

    def exited(self, event: Any, context: Any) -> list[Any]:
        from launch.events import Shutdown

        if event.action not in self.members:
            return []
        # Every member execs its original command in a registered process group;
        # there is no leaf retry loop or separate lifecycle reconnection owner.
        context.add_completion_future(context.asyncio_loop.create_task(self.clear_owner(event.pid)))
        if not context.is_shutdown:
            self.failed = self.failed or event.returncode != 0
            self.normal = self.normal or event.returncode == 0
            _LOG.info("lifecycle member exited pid=%s returncode=%s", event.pid, event.returncode)
            context.emit_event_sync(Shutdown(reason="lifecycle member exited"))
        return []

    async def clear_owner(self, pid: int) -> None:
        for number, timeout in ((signal.SIGINT, 1.5), (signal.SIGTERM, 1.5), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(pid, number)
            except ProcessLookupError:
                self.owner_groups.discard(pid)
                return
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if not _group_exists(pid):
                    self.owner_groups.discard(pid)
                    return
                await asyncio.sleep(0.02)
        self.unsafe = True
        _LOG.error("lifecycle owner group %s still exists; replacement refused", pid)


async def _run_lifecycle_group(packet: LifecycleLaunch) -> int:
    # //Compatible: load the optional SDK at runtime; checkout launch resource
    # directories can otherwise look like a namespace package without ROS.
    launch = importlib.import_module("launch")
    LaunchDescription = launch.LaunchDescription
    LaunchService = launch.LaunchService
    from launch.actions import IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
    from launch.event_handlers import OnProcessExit, OnProcessStart
    from launch.events import Shutdown
    from launch.launch_description_sources import PythonLaunchDescriptionSource

    stopped = asyncio.Event()
    service = None

    def stop(*_args: Any) -> None:
        stopped.set()
        if service is not None:
            service.context.emit_event_sync(Shutdown(reason="lifecycle group cancelled"))

    previous = {number: signal.signal(number, stop) for number in (signal.SIGINT, signal.SIGTERM)}
    try:
        child_lifetime(packet.parent_pid)
        while not stopped.is_set():
            service = LaunchService(noninteractive=True)
            owner = _LifecycleGroup(stop)
            service.context.extend_globals({"senior_lifecycle_recovery": owner})
            service.include_launch_description(
                LaunchDescription(
                    [
                        RegisterEventHandler(OnProcessStart(on_start=owner.started)),
                        RegisterEventHandler(OnProcessExit(on_exit=owner.exited)),
                        OpaqueFunction(function=owner.setup),
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(packet.launch),
                            launch_arguments=packet.arguments.items(),
                        ),
                    ]
                )
            )
            result = await service.run_async()
            for number in previous:
                asyncio.get_running_loop().remove_signal_handler(number)
                signal.signal(number, stop)
            service = None
            if owner.unsafe or owner.owner_groups:
                return 1
            if stopped.is_set() or owner.normal or not owner.failed:
                return 0 if stopped.is_set() else result
            if os.environ.get("SENIOR_RECOVERY_BOUNDARY") == "motion_stack":
                return result or 1
            try:
                await asyncio.wait_for(stopped.wait(), _RETRY_DELAY)
            except asyncio.TimeoutError:
                continue
        return 0
    finally:
        for number, handler in previous.items():
            asyncio.get_running_loop().remove_signal_handler(number)
            signal.signal(number, handler)


def _main() -> int:
    logging.basicConfig(level=logging.INFO, format="[launch_recovery] %(message)s")
    if len(sys.argv) == 3 and sys.argv[1] == "--lifecycle-group":
        return asyncio.run(_run_lifecycle_group(LifecycleLaunch.from_json(sys.argv[2])))
    if len(sys.argv) > 4 and sys.argv[1] == "--owner" and sys.argv[3] == "--":
        _exec_owner(sys.argv[4:], int(sys.argv[2]))
        return 1  # exec never returns on success.
    if len(sys.argv) < 3 or sys.argv[1] != "--":
        _LOG.error("expected private launch prefix followed by -- and original command")
        return 2
    try:
        return run_node(sys.argv[2:])
    except (OSError, ValueError, RuntimeError) as exc:
        _LOG.error("recovery stopped: %s", exc)
        return 1


if __name__ == "__main__":
    raise SystemExit(_main())
