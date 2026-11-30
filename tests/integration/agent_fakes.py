"""In-memory ports for the robot agent tests. Nothing here touches ROS, a socket, or a network."""

from __future__ import annotations

import asyncio
import json
import time
from collections.abc import Awaitable, Callable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Protocol, overload

from pydantic import TypeAdapter
from senior_contracts.json_types import JsonObject, JsonValue
from senior_contracts.learning import (
    LearningStartEnvelope,
    LearningStartReceipt,
    LearningStatus,
    LearningStatusEnvelope,
)
from senior_contracts.responses import TypedResponseEnvelope
from senior_contracts.settings import DrivingValues
from senior_contracts.tasks import TaskEditBody
from senior_contracts.wire import (
    EmptyPayload,
    Envelope,
    ManualIntentEnvelope,
    ManualIntentPayload,
    OperationRequest,
    SimpleEnvelope,
    validate_envelope,
)
from vehicle_manager.agent.snapshots import LiveState, RobotSnapshot
from vehicle_manager.storage.domain_bindings import Waypoint

from vehicle_core.control_messages import ManualIntentRequest, ManualReply
from vehicle_core.errors import DomainError, ErrorCode
from vehicle_core.ipc_models import IpcRequest
from vehicle_core.values import MapRef, Pose2D


class JsonEndpoint(Protocol):
    async def request(self, kind: str, **fields: JsonValue) -> object: ...


class FixtureTransport:
    """Synthetic raw JSON peer for tests of the real typed local decoder."""

    def __init__(self, endpoint: JsonEndpoint) -> None:
        self.endpoint = endpoint

    async def exchange(self, request: IpcRequest) -> object:
        fields = TypeAdapter(JsonObject).validate_json(request.model_dump_json())
        kind = fields.pop("type")
        fields.pop("v")
        assert isinstance(kind, str)
        return await self.endpoint.request(kind, **fields)

    async def notify(self, request: ManualIntentRequest) -> None:
        raise AssertionError("this fixture only supplies request replies")

    async def close(self) -> None:
        pass


ROBOT = "robot-1"
MAP = MapRef("map-1", 3)


def operation(
    kind: str,
    operation_id: str,
    body: dict[str, Any] | None = None,
    *,
    epoch: int = 1,
    expected_revision: int | None = None,
    robot_id: str = ROBOT,
    expires_in: float = 30.0,
) -> OperationRequest:
    fields = dict(body) if body is not None else {"task_id": "fixture-task"}
    if kind in {"task.create", "task.update"}:
        fields = {
            "map_id": MAP.map_id,
            "reference_revision": MAP.reference_revision,
            "waypoint_ids": ["point-a"],
            "schedule": {"kind": "interval", "every_seconds": 60},
            "timezone": "Asia/Shanghai",
            "enabled": True,
            "created_at": "2026-01-01T00:00:00+00:00",
            **fields,
        }
    request = validate_envelope(
        json.dumps(
            {
                "v": 1,
                "robot_id": robot_id,
                "session_id": "session-1",
                "connection_epoch": epoch,
                "request_id": f"req-{operation_id}",
                "seq": 1,
                "expires_at": time.time() + expires_in,
                "type": kind,
                "payload": {
                    "operation_id": operation_id,
                    "expected_revision": expected_revision,
                    "body": fields,
                },
            }
        ).encode(),
        robot_id,
    )
    assert isinstance(request, OperationRequest)
    return request


def simple(
    kind: str, *, seq: int, epoch: int = 1, robot_id: str = ROBOT, request_id: str | None = None
) -> SimpleEnvelope:
    return SimpleEnvelope(
        v=1,
        robot_id=robot_id,
        session_id="session-1",
        connection_epoch=epoch,
        request_id=request_id or f"req-{kind}-{seq}",
        seq=seq,
        expires_at=time.time() + 30,
        type=kind,  # type: ignore[arg-type]
        payload=EmptyPayload(),
    )


def stop(epoch: int = 1, robot_id: str = ROBOT, seq: int = 2) -> SimpleEnvelope:
    return simple("drive.stop", seq=seq, epoch=epoch, robot_id=robot_id, request_id="req-stop")


def velocity(
    epoch: int = 1, robot_id: str = ROBOT, seq: int = 3, vx: float = 0.2
) -> ManualIntentEnvelope:
    return ManualIntentEnvelope(
        v=1,
        robot_id=robot_id,
        session_id="session-1",
        connection_epoch=epoch,
        request_id="req-velocity",
        seq=seq,
        expires_at=time.time() + 5,
        type="drive.intent",
        payload=ManualIntentPayload(
            authority_id="test-authority", gesture=1, sequence=seq, linear=vx, turn=0.0, gear="low"
        ),
    )


async def until(predicate: Callable[[], bool], timeout: float = 2.0) -> None:
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() > deadline:
            raise AssertionError("condition was not reached in time")
        await asyncio.sleep(0.005)


class FakeLink:
    def __init__(self, epoch: int) -> None:
        self.epoch = epoch
        self.inbox: asyncio.Queue[Envelope | object | None] = asyncio.Queue()
        self.responses: list[TypedResponseEnvelope] = []
        self.snapshots: list[RobotSnapshot] = []
        self.heartbeats = 0
        self.closed = False

    async def recv(self) -> Envelope | object:
        item = await self.inbox.get()
        if item is None:
            raise ConnectionError("link dropped")
        return item

    async def send_response(self, envelope: TypedResponseEnvelope) -> None:
        self.responses.append(envelope)

    async def send_snapshot(self, snapshot: RobotSnapshot) -> None:
        self.snapshots.append(snapshot)

    async def send_heartbeat(self) -> None:
        self.heartbeats += 1

    async def close(self) -> None:
        self.closed = True

    def drop(self) -> None:
        self.inbox.put_nowait(None)


class FakeConnector:
    """Hands out one link per connection attempt; later attempts wait for the next link."""

    def __init__(self, *links: FakeLink) -> None:
        self._queue: asyncio.Queue[FakeLink] = asyncio.Queue()
        for link in links:
            self._queue.put_nowait(link)

    def add(self, link: FakeLink) -> None:
        self._queue.put_nowait(link)

    async def __call__(self) -> FakeLink:
        return await self._queue.get()


class FakeMotion:
    def __init__(self, events: list[str] | None = None) -> None:
        self.events: list[str] = events if events is not None else []

    async def manual(
        self,
        envelope: Envelope,
        *,
        received_steady: float | None = None,
        deadline_steady: float | None = None,
        driving: DrivingValues | None = None,
        driving_version: int | None = None,
    ) -> ManualReply:
        self.events.append(f"forward:{envelope.type}")
        return ManualReply(v=1, authority_id="test-authority", state="prepared")

    async def learning_available(self) -> bool:
        return False

    @overload
    async def learning(
        self, envelope: LearningStartEnvelope, *, received_steady: float, deadline_steady: float
    ) -> LearningStartReceipt: ...
    @overload
    async def learning(
        self, envelope: LearningStatusEnvelope, *, received_steady: float, deadline_steady: float
    ) -> LearningStatus: ...
    async def learning(
        self,
        envelope: LearningStartEnvelope | LearningStatusEnvelope,
        *,
        received_steady: float,
        deadline_steady: float,
    ) -> LearningStartReceipt | LearningStatus:
        raise DomainError(ErrorCode.UNAVAILABLE, "learning fixture unavailable")

    async def send_intent(
        self, envelope: ManualIntentEnvelope, *, received_steady: float, deadline_steady: float
    ) -> None:
        self.events.append(f"forward:{envelope.type}")

    async def stop(self, envelope: SimpleEnvelope) -> None:
        self.events.append(f"stop:{envelope.request_id}")

    async def estop_received(self, envelope: SimpleEnvelope, *, received_steady: float) -> None:
        await self.estop(envelope)

    async def estop(self, envelope: SimpleEnvelope) -> None:
        self.events.append(f"estop:{envelope.request_id}")

    async def forward(self, envelope: Envelope) -> None:
        self.events.append(f"forward:{envelope.type}")

    async def disable(self, connection_epoch: int) -> None:
        self.events.append(f"disable:{connection_epoch}")

    async def exit(self) -> None:
        self.events.append("exit")

    async def call(self, name: str) -> Any:
        return name

    async def close(self) -> None:
        self.events.append("close")


class FakeTasks:
    def __init__(self) -> None:
        self.calls: list[tuple[str, Mapping[str, Any], int | None]] = []
        self.committed: list[str] = []
        self.revision = 1
        self.gate: asyncio.Event | None = None
        self.fail: DomainError | None = None

    async def _commit(self, name: str, body: Mapping[str, Any], expected: int | None) -> int:
        self.calls.append((name, body, expected))
        if self.gate is not None:
            await self.gate.wait()
        if self.fail is not None:
            raise self.fail
        if expected is not None and expected != self.revision:
            raise DomainError(ErrorCode.CONFLICT, "revision conflict")
        self.revision += 1
        self.committed.append(name)
        return self.revision

    async def create(self, body: TaskEditBody) -> int:
        return await self._commit("create", body.model_dump(mode="json"), None)

    async def update(self, body: TaskEditBody, expected_revision: int) -> int:
        return await self._commit("update", body.model_dump(mode="json"), expected_revision)

    async def delete(self, task_id: str, expected_revision: int, *, operation_id: str) -> int:
        return await self._commit("delete", {"task_id": task_id}, expected_revision)

    async def set_enabled(self, task_id: str, enabled: bool, expected_revision: int) -> int:
        return await self._commit(
            "enable", {"task_id": task_id, "enabled": enabled}, expected_revision
        )


class FakeHome:
    def __init__(self) -> None:
        self.calls = 0
        self.revision = 0

    async def home_revision(self) -> int:
        return self.revision

    async def set_current(self, expected_revision: int) -> int:
        self.calls += 1
        self.revision = expected_revision + 1
        return self.revision


class FakeMaps:
    def __init__(self) -> None:
        self.gate: asyncio.Event | None = None
        self.calls: list[str] = []

    async def _run(self, name: str) -> None:
        self.calls.append(name)
        if self.gate is not None:
            await self.gate.wait()

    async def export(self, operation_id: str, map_ref: MapRef, destination: Path) -> None:
        await self._run("export")

    async def import_(self, operation_id: str, path: Path) -> None:
        await self._run("import")

    async def clear(self, operation_id: str, expected: MapRef) -> None:
        await self._run("clear")


@dataclass
class FakeState:
    task_revision: int = 4
    runnable_task_ids: tuple[str, ...] = ()
    localized: bool = True
    execution_status: str = "idle"
    navigation_ready: bool | None = None
    calls: int = field(default=0)

    async def collect(self) -> LiveState:
        self.calls += 1
        home = Waypoint(
            id="home",
            kind="home",
            pose=Pose2D(0.0, 0.0, 0.0),
            map_ref=MAP,
            anchor_id="anchor-1",
            source_robot_id=ROBOT,
            status="ready",
        )
        return LiveState(
            localized=self.localized,
            map_ref=MAP,
            home=home,
            task_revision=self.task_revision,
            runnable_task_ids=self.runnable_task_ids,
            execution_status=self.execution_status,
            navigation_ready=self.navigation_ready,
        )


NoCleanup = Callable[[], Awaitable[None]]
