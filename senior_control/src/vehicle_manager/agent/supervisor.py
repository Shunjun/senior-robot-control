"""Agent connection supervisor: socket heartbeat, background watch and uplink retry.

No ROS import or motion-sample queue is owned by this supervisor.
"""

import asyncio
import logging
import math
from collections.abc import Awaitable, Callable, Mapping
from types import TracebackType

from senior_contracts.json_types import JsonValue
from senior_contracts.wire import HEARTBEAT_INTERVAL_MS

logger = logging.getLogger("vehicle_manager.agent.supervisor")


class AuthRejected(Exception):
    """The cloud refused the device credential; retrying cannot help."""


class Supervisor:
    def __init__(
        self,
        *,
        send_heartbeat: Callable[[], Awaitable[None]],
        call_ros: Callable[[str], Awaitable[JsonValue]],
        connect: Callable[[], Awaitable[bool | None]] | None = None,
        background: Mapping[str, Callable[[], Awaitable[None]]] | None = None,
        heartbeat_ms: float = HEARTBEAT_INTERVAL_MS,
        retry_delay_ms: float = 1000,
        max_retry_delay: float | None = None,
        shutdown_timeout_ms: float = 1000,
        on_fault: Callable[[str, str], Awaitable[None]] | None = None,
    ) -> None:
        if (
            heartbeat_ms <= 0
            or retry_delay_ms < 0
            or not math.isfinite(shutdown_timeout_ms)
            or shutdown_timeout_ms <= 0
        ):
            raise ValueError("heartbeat and retry delay must be positive")
        self._send_heartbeat = send_heartbeat
        self._call_ros = call_ros
        self._connect = connect
        self._background = dict(background or {})
        self._heartbeat_seconds = heartbeat_ms / 1000
        self._shutdown_timeout = shutdown_timeout_ms / 1000
        self._on_fault = on_fault
        self._retry_delay = retry_delay_ms / 1000
        self._max_retry_delay = (
            max(self._retry_delay * 30, self._retry_delay)
            if max_retry_delay is None
            else max_retry_delay
        )
        self._tasks: list[asyncio.Task[None]] = []
        self._running = False
        self.state = "idle"
        self.revoked_reason: str | None = None

    @property
    def motion_allowed(self) -> bool:
        return self._running and self.revoked_reason is None

    async def __aenter__(self) -> "Supervisor":
        if self._running or self._tasks:
            raise RuntimeError("supervisor already started")
        self._running = True
        self.state = "running"
        self._spawn(self._heartbeat_loop())
        for name, factory in self._background.items():
            self._spawn(self._watch(name, factory))
        if self._connect is not None:
            self._spawn(self._uplink_loop(self._connect))
        return self

    async def __aexit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        self._running = False
        tasks = list(self._tasks)
        for task in tasks:
            task.cancel()
        done, pending = await asyncio.wait(tasks, timeout=self._shutdown_timeout)
        await asyncio.gather(*done, return_exceptions=True)
        self._tasks = list(pending)
        if pending:
            self.state = "shutdown_failed"
            for task in pending:
                task.cancel()
            raise RuntimeError("supervisor tasks did not stop before shutdown deadline")
        self.state = "stopped"

    def _spawn(self, coroutine: Awaitable[None]) -> None:
        self._tasks.append(asyncio.ensure_future(coroutine))

    async def request_ros(self, name: str) -> JsonValue:
        """Run the injected ROS call in the caller's task; the heartbeat has its own task."""
        return await self._call_ros(name)

    def revoke(self, reason: str) -> None:
        """Stop accepting and draining motion now. Safe to call from a signal handler."""
        self._revoke(reason)

    def _revoke(self, reason: str) -> None:
        if self.revoked_reason is None:
            self.revoked_reason = reason
            logger.error("motion revoked: %s", reason)

    async def _fault(self, name: str, reason: str) -> None:
        if self._on_fault is not None:
            await self._on_fault(name, reason)

    async def _heartbeat_loop(self) -> None:
        loop = asyncio.get_running_loop()
        interval = self._heartbeat_seconds
        deadline = loop.time()
        while self._running:
            try:
                await self._send_heartbeat()
            except Exception:
                logger.warning("heartbeat failed", exc_info=True)
            # A send completing during shutdown must not schedule another heartbeat.
            if not self._running:
                return
            deadline += interval
            now = loop.time()
            if deadline < now:
                deadline = now
            await asyncio.sleep(deadline - now)

    async def _watch(self, name: str, factory: Callable[[], Awaitable[None]]) -> None:
        try:
            await factory()
        except Exception:
            logger.exception("background task %s failed", name)
            if self._running:
                await self._fault(name, f"background task {name} failed")
        else:
            if self._running:
                await self._fault(name, f"background task {name} ended")

    async def _uplink_loop(self, connect: Callable[[], Awaitable[bool | None]]) -> None:
        delay = self._retry_delay
        while self._running:
            self.state = "connecting"
            try:
                healthy = await connect()
            except AuthRejected:
                self.state = "auth_failed"
                self._revoke("device credential rejected")
                return
            except Exception:
                logger.warning("uplink failed", exc_info=True)
                self.state = "reconnecting"
            else:
                self.state = "reconnecting"
                # //Compatible: existing connect callbacks return None on success.
                if healthy is not False:
                    delay = self._retry_delay
            if not self._running:
                return
            await asyncio.sleep(delay)
            delay = min(max(delay * 2, self._retry_delay), self._max_retry_delay)
