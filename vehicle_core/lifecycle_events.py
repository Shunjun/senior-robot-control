"""Bounded, one-way local lifecycle facts; never a motion or recovery transport."""

import asyncio
import json
import logging
import os
from collections.abc import Callable, Mapping
from typing import Any, Protocol

from pydantic import TypeAdapter
from senior_contracts.json_types import JsonObject, JsonValue
from senior_contracts.snapshot import ModuleFault

_JSON_OBJECT = TypeAdapter(JsonObject)
_OPTIONAL_INT = TypeAdapter(int | None)

# //Compatible: preserve the existing lifecycle logger and its filters.
logger = logging.getLogger("vehicle_core.lifecycle_events")
READ_FD = "SENIOR_RUNTIME_EVENTS_READ_FD"
WRITE_FD = "SENIOR_RUNTIME_EVENTS_WRITE_FD"
MAX_EVENT_BYTES = 2048  # Below POSIX PIPE_BUF: concurrent lifecycle writers stay atomic.


class _Omitted:
    pass


_OMITTED = _Omitted()


def _event(
    module: str,
    phase: str,
    detail: str,
    *,
    lost: int | None | _Omitted = _OMITTED,
    pid: int | None | _Omitted = _OMITTED,
    returncode: int | None | _Omitted = _OMITTED,
    component: str | None | _Omitted = _OMITTED,
    resource_module: str | None | _Omitted = _OMITTED,
    process_start: int | None | _Omitted = _OMITTED,
    **facts: JsonValue,
) -> ModuleFault:
    value = ModuleFault(module=module[:64], phase=phase[:64], detail=detail[:256])
    if not isinstance(lost, _Omitted):
        value.lost = lost
    if not isinstance(pid, _Omitted):
        value.pid = pid
    if not isinstance(returncode, _Omitted):
        value.returncode = returncode
    if not isinstance(component, _Omitted):
        value.component = component
    if not isinstance(resource_module, _Omitted):
        value.resource_module = resource_module
    if not isinstance(process_start, _Omitted):
        value.process_start = process_start
    # Remaining keys are the original dynamic diagnostic extension, never fixed fields.
    value.__pydantic_extra__ = facts
    return value


def _event_json(value: ModuleFault) -> JsonObject:
    return _JSON_OBJECT.validate_python(value.model_dump(mode="json"))


def emit(
    fd: int,
    module: str,
    phase: str,
    detail: str = "",
    *,
    lost: int | None | _Omitted = _OMITTED,
    pid: int | None | _Omitted = _OMITTED,
    returncode: int | None | _Omitted = _OMITTED,
    component: str | None | _Omitted = _OMITTED,
    resource_module: str | None | _Omitted = _OMITTED,
    process_start: int | None | _Omitted = _OMITTED,
    **facts: JsonValue,
) -> bool:
    value = _event(
        module,
        phase,
        detail,
        lost=lost,
        pid=pid,
        returncode=returncode,
        component=component,
        resource_module=resource_module,
        process_start=process_start,
        **facts,
    )
    raw = json.dumps(_event_json(value), ensure_ascii=True).encode() + b"\n"
    if len(raw) > MAX_EVENT_BYTES:
        return False
    try:
        return os.write(fd, raw) == len(raw)
    except OSError:
        return False


class LifecycleEvents:
    def __init__(self) -> None:
        self.reader, self.writer = os.pipe()
        os.set_blocking(self.writer, False)
        self.lost = 0

    def agent_environment(self, environment: Mapping[str, str]) -> dict[str, str]:
        result = dict(environment)
        result.pop(WRITE_FD, None)
        result[READ_FD] = str(self.reader)
        return result

    def child_environment(self, environment: Mapping[str, str]) -> dict[str, str]:
        result = dict(environment)
        result.pop(READ_FD, None)
        result[WRITE_FD] = str(self.writer)
        return result

    def report(
        self,
        module: str,
        phase: str,
        detail: str = "",
        *,
        pid: int | None | _Omitted = _OMITTED,
        returncode: int | None | _Omitted = _OMITTED,
        component: str | None | _Omitted = _OMITTED,
        resource_module: str | None | _Omitted = _OMITTED,
        process_start: int | None | _Omitted = _OMITTED,
        **facts: JsonValue,
    ) -> None:
        context = _event_json(
            _event(
                module,
                phase,
                detail,
                lost=_OMITTED,
                pid=pid,
                returncode=returncode,
                component=component,
                resource_module=resource_module,
                process_start=process_start,
                **facts,
            )
        )
        logger.warning(
            "runtime lifecycle %s %s: %s %s",
            module,
            phase,
            detail,
            {
                key: item
                for key, item in context.items()
                if key not in {"module", "phase", "detail"}
            },
        )
        if emit(
            self.writer,
            module,
            phase,
            detail,
            lost=self.lost,
            pid=pid,
            returncode=returncode,
            component=component,
            resource_module=resource_module,
            process_start=process_start,
            **facts,
        ):
            self.lost = 0
        else:
            self.lost += 1

    def close_reader(self) -> None:
        if self.reader >= 0:
            os.close(self.reader)
            self.reader = -1

    def close(self) -> None:
        self.close_reader()
        if self.writer >= 0:
            os.close(self.writer)
            self.writer = -1


def _launch_field(value: object, name: str) -> object:
    return getattr(value, name)


class LaunchExitContext(Protocol):
    @property
    def is_shutdown(self) -> bool: ...
    def emit_event_sync(self, event: object) -> None: ...


def report_ros_exit(event: object, context: LaunchExitContext) -> list[object]:
    """Launch sees its own children; record facts without a global Shutdown event."""
    pid = _OPTIONAL_INT.validate_python(_launch_field(event, "pid"), strict=True)
    returncode = _OPTIONAL_INT.validate_python(_launch_field(event, "returncode"), strict=True)
    detail = f"pid={pid} returncode={returncode}"
    logger.error("ROS process exited: %s", detail)
    raw = os.environ.get(WRITE_FD)
    if raw is not None:
        emit(int(raw), "ros_child", "exited", detail, pid=pid, returncode=returncode)
    if os.environ.get("SENIOR_RECOVERY_BOUNDARY") == "motion_stack" and not context.is_shutdown:
        from launch.events import Shutdown

        # Leaf prefixes do not add retry budgets inside the service-owned stack.
        context.emit_event_sync(Shutdown(reason="owned motion member exited"))
    return []


async def observe(fd: int, receive: Callable[[JsonObject], None]) -> None:
    reader = asyncio.StreamReader(limit=MAX_EVENT_BYTES)
    protocol = asyncio.StreamReaderProtocol(reader)
    transport, _ = await asyncio.get_running_loop().connect_read_pipe(
        lambda: protocol, os.fdopen(fd, "rb", buffering=0)
    )
    try:
        while True:
            try:
                raw = await reader.readline()
            except ValueError:
                receive(
                    _event_json(
                        ModuleFault(module="observer", phase="unavailable", detail="oversize frame")
                    )
                )
                return
            if not raw:
                receive(
                    _event_json(
                        ModuleFault(module="observer", phase="unavailable", detail="lifecycle EOF")
                    )
                )
                return
            try:
                value = ModuleFault.model_validate_json(raw)
                if len(value.module) > 64 or len(value.phase) > 64 or len(value.detail) > 256:
                    raise ValueError("invalid lifecycle frame")
            except (ValueError, UnicodeError):
                receive(
                    _event_json(
                        ModuleFault(module="observer", phase="unavailable", detail="invalid frame")
                    )
                )
                continue
            receive(_event_json(value))
    finally:
        transport.close()


class ResourceProcesses:
    """Owned process roots, with birth identities retained across exit notifications."""

    def __init__(self, module: str, fd: int | None = None) -> None:
        self.module = module
        self.fd = fd
        self.births: dict[int, int] = {}

    def _emit(self, phase: str, pid: int, birth: int) -> None:
        value = self.fd if self.fd is not None else os.environ.get(WRITE_FD)
        if value is not None:
            emit(
                int(value),
                "resources",
                phase,
                resource_module=self.module,
                pid=pid,
                process_start=birth,
            )

    def started(self, pid: int) -> None:
        from pathlib import Path

        try:
            raw = (Path("/proc") / str(pid) / "stat").read_text()
            birth = int(raw[raw.rfind(")") + 1 :].split()[19])
        except (OSError, ValueError, IndexError):
            return
        self.births[pid] = birth
        self._emit("resource_started", pid, birth)

    def exited(self, pid: int) -> None:
        birth = self.births.pop(pid, None)
        if birth is not None:
            self._emit("resource_exited", pid, birth)


def resource_handlers(module: str, actions: list[Any]) -> list[Any]:
    """Bind to explicit actions; sibling safety/sensor launches are never attributed."""
    from launch.actions import RegisterEventHandler
    from launch.event_handlers import OnProcessExit, OnProcessStart

    owner = ResourceProcesses(module)

    def started(event: Any, context: Any) -> list[Any]:
        owner.started(event.pid)
        return []

    def exited(event: Any, context: Any) -> list[Any]:
        owner.exited(event.pid)
        return []

    return [
        handler
        for action in actions
        for handler in (
            RegisterEventHandler(OnProcessStart(target_action=action, on_start=started)),
            RegisterEventHandler(OnProcessExit(target_action=action, on_exit=exited)),
        )
    ]
