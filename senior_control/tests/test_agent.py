"""Task 14 robot agent contract.

Interface assumed by these tests:

* ``Agent(robot_id, *, connector, journal, tasks, home, maps, state, motion, ...)`` owns no
  cloud database and no rclpy executor. Every port is injected.
* ``await agent.dispatch(envelope)`` returns ``OperationResult`` only when the robot
  transaction committed, or when the stored result of an earlier identical operation is
  replayed. A rejection raises ``DomainError``.
* ``await agent.run()`` connects through ``connector``, publishes a full snapshot on every
  connection, and answers each command with a ``ResponseEnvelope`` on the same link.
"""

from __future__ import annotations

import asyncio
import json
import time
from collections.abc import AsyncIterator
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import pytest
from agent_fakes import (
    MAP,
    ROBOT,
    FakeConnector,
    FakeHome,
    FakeLink,
    FakeMaps,
    FakeMotion,
    FakeState,
    FakeTasks,
    FixtureTransport,
    operation,
    simple,
    stop,
    until,
)
from cloud.snapshots import SnapshotCache
from pydantic import ValidationError
from senior_contracts.tasks import TaskEditBody
from senior_contracts.wire import SnapshotEnvelope, TaskSummaryPayload
from vehicle_manager.agent.dispatcher import Deadlines
from vehicle_manager.agent.local_clients import LocalClient
from vehicle_manager.agent.production_bindings import AgentJournal
from vehicle_manager.agent.request_bindings import StoreTaskPort
from vehicle_manager.agent.runtime_bindings import Agent
from vehicle_manager.agent.snapshot_decode import snapshot_from_envelope
from vehicle_manager.agent.snapshots import RobotSnapshot, TaskSummary, snapshot_envelope
from vehicle_manager.storage.bindings import Database
from vehicle_manager.storage.domain_bindings import TaskStore
from vehicle_manager.tasks.models import TaskDefinition
from vehicle_manager.tasks.schedule import Schedule

from vehicle_core.errors import DomainError, ErrorCode
from vehicle_core.values import OperationResult, OperationStatus


@dataclass
class Rig:
    agent: Agent
    connector: FakeConnector
    journal: AgentJournal
    tasks: FakeTasks
    home: FakeHome
    maps: FakeMaps
    motion: FakeMotion
    state: FakeState


@pytest.fixture
async def rig(tmp_path: Path) -> AsyncIterator[Rig]:
    async with Database(tmp_path / "robot.db") as database:
        journal = AgentJournal(database, robot_id=ROBOT)
        await journal.prepare()
        connector = FakeConnector()
        tasks, home, maps, motion, state = (
            FakeTasks(),
            FakeHome(),
            FakeMaps(),
            FakeMotion(),
            FakeState(),
        )
        agent = Agent(
            ROBOT,
            connector=connector,
            journal=journal,
            tasks=tasks,
            home=home,
            maps=maps,
            state=state,
            motion=motion,
            deadlines=Deadlines(edit=1.0, map=0.4, safety_ms=500.0),
            heartbeat_ms=20,
            retry_delay_ms=10,
        )
        yield Rig(agent, connector, journal, tasks, home, maps, motion, state)


async def start(rig: Rig, *links: FakeLink) -> asyncio.Task[None]:
    for link in links:
        rig.connector.add(link)
    task = asyncio.ensure_future(rig.agent.run())
    await until(lambda: rig.agent.connected)
    return task


async def finish(task: asyncio.Task[None], rig: Rig) -> None:
    rig.agent.request_shutdown()
    await asyncio.wait_for(task, timeout=2)


def test_agent_exposes_contract() -> None:
    assert asyncio.iscoroutinefunction(Agent.run)
    assert asyncio.iscoroutinefunction(Agent.dispatch)
    assert asyncio.iscoroutinefunction(Agent.publish_snapshot)
    fields = set(RobotSnapshot.__dataclass_fields__)
    assert {
        "robot_id",
        "connected",
        "localized",
        "map_ref",
        "home",
        "task_revision",
        "execution_status",
        "collected_at",
    } <= fields


async def test_edit_ack_only_after_device_commit(rig: Rig) -> None:
    link = FakeLink(epoch=1)
    task = await start(rig, link)
    rig.tasks.gate = asyncio.Event()
    link.inbox.put_nowait(operation("task.create", "op-ack", {"task_id": "t1"}))
    await until(lambda: len(rig.tasks.calls) == 1)
    await asyncio.sleep(0.05)
    assert link.responses == []
    assert rig.tasks.committed == []
    stored = await rig.journal.get("op-ack")
    assert stored is not None and stored.status is not OperationStatus.SUCCEEDED

    rig.tasks.gate.set()
    await until(lambda: len(link.responses) == 1)
    assert rig.tasks.committed == ["create"]
    reply = link.responses[0].payload
    assert reply.ok is True and reply.status == "succeeded" and reply.operation_id == "op-ack"
    stored = await rig.journal.get("op-ack")
    assert stored is not None and stored.status is OperationStatus.SUCCEEDED
    await finish(task, rig)


async def test_failed_commit_is_never_reported_as_success(rig: Rig) -> None:
    store = TaskStore(rig.journal._database, robot_id=ROBOT)
    await store.prepare()
    rig.agent._dispatcher._tasks = StoreTaskPort(store, robot_id=ROBOT)
    link = FakeLink(epoch=1)
    task = await start(rig, link)
    body = task_body("invalid-schedule")
    body["schedule"] = {"kind": "cron", "expression": "not-a-cron"}
    request = operation("task.create", "op-bad", body)
    try:
        link.inbox.put_nowait(request)
        await until(lambda: len(link.responses) == 1)
        reply = link.responses[0].payload
        assert reply.ok is False and reply.error is ErrorCode.VALIDATION
        stored = await rig.journal.get("op-bad")
        assert stored is not None and stored.status is OperationStatus.FAILED
        assert stored.error is ErrorCode.VALIDATION
        assert await store.list_tasks() == ()
        link.inbox.put_nowait(request)
        await until(lambda: len(link.responses) == 2)
        replayed = link.responses[-1].payload
        assert replayed.ok is False and replayed.error is ErrorCode.VALIDATION
        assert replayed.status == "failed"
        assert await rig.journal.get("op-bad") == stored
        assert await store.list_tasks() == ()
    finally:
        await finish(task, rig)


async def test_offline_edit_fails_not_queued(rig: Rig) -> None:
    assert not rig.agent.connected
    with pytest.raises(DomainError) as caught:
        await rig.agent.dispatch(operation("task.create", "op-offline", {"task_id": "t1"}))
    assert caught.value.code is ErrorCode.OFFLINE
    assert rig.tasks.calls == []
    assert await rig.journal.get("op-offline") is None

    task = await start(rig, FakeLink(epoch=1))
    await asyncio.sleep(0.1)
    assert rig.tasks.calls == []
    await finish(task, rig)


async def test_operation_id_deduplicates(rig: Rig) -> None:
    task = await start(rig, FakeLink(epoch=1))
    first = await rig.agent.dispatch(
        operation("task.update", "op-dup", {"task_id": "t"}, expected_revision=1)
    )
    again = await rig.agent.dispatch(
        operation("task.update", "op-dup", {"task_id": "t"}, expected_revision=1)
    )
    assert first == again == OperationResult("op-dup", OperationStatus.SUCCEEDED)
    assert len(rig.tasks.calls) == 1
    await finish(task, rig)


async def test_same_operation_id_with_different_content_conflicts(rig: Rig) -> None:
    task = await start(rig, FakeLink(epoch=1))
    await rig.agent.dispatch(
        operation("task.update", "op-1", {"task_id": "a"}, expected_revision=1)
    )
    with pytest.raises(DomainError) as caught:
        await rig.agent.dispatch(
            operation("task.update", "op-1", {"task_id": "b"}, expected_revision=1)
        )
    assert caught.value.code is ErrorCode.CONFLICT
    assert len(rig.tasks.calls) == 1
    await finish(task, rig)


async def test_expected_revision_rejects_stale_write(rig: Rig) -> None:
    task = await start(rig, FakeLink(epoch=1))
    await rig.agent.dispatch(
        operation("task.update", "op-new", {"task_id": "t"}, expected_revision=1)
    )
    assert rig.tasks.revision == 2
    with pytest.raises(DomainError) as caught:
        await rig.agent.dispatch(
            operation("task.update", "op-stale", {"task_id": "t"}, expected_revision=1)
        )
    assert caught.value.code is ErrorCode.CONFLICT
    assert rig.tasks.revision == 2
    stored = await rig.journal.get("op-stale")
    assert stored is not None and stored.status is OperationStatus.FAILED
    await finish(task, rig)


async def test_reconnect_fetches_full_snapshot(rig: Rig) -> None:
    first, second = FakeLink(epoch=1), FakeLink(epoch=2)
    task = await start(rig, first)
    await until(lambda: len(first.snapshots) == 1)
    assert first.snapshots[0].connected is True
    assert first.snapshots[0].map_ref == MAP
    assert first.snapshots[0].task_revision == 4

    rig.state.task_revision = 9
    first.drop()
    await until(lambda: not rig.agent.connected)
    rig.connector.add(second)
    await until(lambda: len(second.snapshots) == 1)
    snapshot = second.snapshots[0]
    assert isinstance(snapshot, RobotSnapshot)
    assert snapshot.task_revision == 9
    assert snapshot.home is not None and snapshot.localized is True
    assert abs(snapshot.collected_at - time.time()) < 5
    assert first.closed
    await finish(task, rig)


async def test_reconnect_rejects_old_command_but_returns_committed_result(rig: Rig) -> None:
    first, second = FakeLink(epoch=1), FakeLink(epoch=2)
    task = await start(rig, first)
    committed = operation("task.update", "op-done", {"task_id": "t"}, epoch=1, expected_revision=1)
    await rig.agent.dispatch(committed)
    first.drop()
    await until(lambda: not rig.agent.connected)
    rig.connector.add(second)
    await until(lambda: rig.agent.connected and len(second.snapshots) == 1)

    replay = await rig.agent.dispatch(committed)
    assert replay == OperationResult("op-done", OperationStatus.SUCCEEDED)
    assert len(rig.tasks.calls) == 1

    with pytest.raises(DomainError) as caught:
        await rig.agent.dispatch(operation("task.create", "op-late", {"task_id": "n"}, epoch=1))
    assert caught.value.code is ErrorCode.CONFLICT
    assert len(rig.tasks.calls) == 1

    queried = await rig.agent.dispatch(operation("operation.query", "op-done", epoch=2))
    assert queried.status is OperationStatus.SUCCEEDED
    await finish(task, rig)


async def test_unknown_operation_query_is_reported(rig: Rig) -> None:
    task = await start(rig, FakeLink(epoch=1))
    with pytest.raises(DomainError) as caught:
        await rig.agent.dispatch(operation("operation.query", "never-issued"))
    assert caught.value.code is ErrorCode.OPERATION_UNKNOWN
    await finish(task, rig)


async def test_long_map_export_does_not_block_heartbeat_or_stop(rig: Rig) -> None:
    link = FakeLink(epoch=1)
    task = await start(rig, link)
    rig.maps.gate = asyncio.Event()
    export = asyncio.ensure_future(
        rig.agent.dispatch(
            operation(
                "map.export",
                "op-export",
                {"map_id": MAP.map_id, "reference_revision": 3, "name": "export-1"},
            )
        )
    )
    await until(lambda: rig.maps.calls == ["export"])
    beats = link.heartbeats
    started = time.monotonic()
    result = await rig.agent.dispatch(stop())
    assert time.monotonic() - started < 0.1
    assert result.status is OperationStatus.SUCCEEDED
    assert rig.motion.events.count("stop:req-stop") == 1
    await asyncio.sleep(0.1)
    assert link.heartbeats >= beats + 3
    assert not export.done()

    with pytest.raises(DomainError) as caught:
        await export
    assert caught.value.code is ErrorCode.TIMEOUT
    stored = await rig.journal.get("op-export")
    assert stored is not None and stored.status is OperationStatus.NEEDS_REVIEW
    await finish(task, rig)


async def test_dropped_link_disables_its_epoch(rig: Rig) -> None:
    link = FakeLink(epoch=4)
    task = await start(rig, link)
    link.drop()
    await until(lambda: "disable:4" in rig.motion.events)
    with pytest.raises(DomainError) as caught:
        await rig.agent.dispatch(simple("control.acquire", seq=2, epoch=4))
    assert caught.value.code is ErrorCode.OFFLINE
    assert not [event for event in rig.motion.events if event.startswith("forward")]
    await finish(task, rig)


async def test_wrong_robot_envelope_is_rejected(rig: Rig) -> None:
    task = await start(rig, FakeLink(epoch=1))
    with pytest.raises(DomainError) as caught:
        await rig.agent.dispatch(operation("task.create", "op-x", robot_id="robot-2"))
    assert caught.value.code is ErrorCode.VALIDATION
    assert rig.tasks.calls == []
    await finish(task, rig)


async def test_expired_command_is_rejected(rig: Rig) -> None:
    task = await start(rig, FakeLink(epoch=1))
    with pytest.raises(DomainError) as caught:
        await rig.agent.dispatch(operation("task.create", "op-old", expires_in=-1))
    assert caught.value.code is ErrorCode.TIMEOUT
    assert rig.tasks.calls == []
    await finish(task, rig)


async def test_published_snapshot_carries_the_home_edit_revision(rig: Rig) -> None:
    """The page can only send the revision the store will compare."""
    task = await start(rig, FakeLink(epoch=1))
    unset = await rig.agent.publish_snapshot(ROBOT)
    assert unset.home_revision == 0
    frame = snapshot_envelope(
        unset,
        robot_id=ROBOT,
        session_id="session-1",
        connection_epoch=1,
        request_id="snap-0",
        seq=1,
        expires_at=9e9,
    )
    assert frame.payload.home_revision == 0
    assert snapshot_from_envelope(frame).home_revision == 0

    rig.home.revision = 4
    published = await rig.agent.publish_snapshot(ROBOT)
    assert published.home_revision == 4
    frame = snapshot_envelope(
        published,
        robot_id=ROBOT,
        session_id="session-1",
        connection_epoch=1,
        request_id="snap-4",
        seq=2,
        expires_at=9e9,
    )
    assert frame.payload.home_revision == 4
    assert snapshot_from_envelope(frame).home_revision == 4
    await finish(task, rig)


async def test_publish_snapshot_checks_robot(rig: Rig) -> None:
    task = await start(rig, FakeLink(epoch=1))
    snapshot = await rig.agent.publish_snapshot(ROBOT)
    assert snapshot.robot_id == ROBOT and snapshot.connected is True
    with pytest.raises(DomainError):
        await rig.agent.publish_snapshot("robot-2")
    await finish(task, rig)


def cache_frame(snapshot: RobotSnapshot):
    return snapshot_envelope(
        snapshot,
        robot_id=snapshot.robot_id,
        session_id="agent",
        connection_epoch=1,
        request_id="snapshot",
        seq=0,
        expires_at=time.time() + 60.0,
    )


def test_cloud_cache_marks_offline_snapshot_stale() -> None:
    now = [1000.0]
    cache = SnapshotCache(stale_after=5.0, clock=lambda: now[0])
    assert cache.get(ROBOT) is None
    snapshot = RobotSnapshot(
        robot_id=ROBOT,
        connected=True,
        localized=True,
        map_ref=MAP,
        home=None,
        task_revision=2,
        execution_status="idle",
        collected_at=999.0,
    )
    cache.store(cache_frame(snapshot))
    live = cache.get(ROBOT)
    assert live is not None and live.stale is False and live.last_synced_at == 1000.0

    now[0] = 1003.0
    cache.mark_offline(ROBOT)
    cached = cache.get(ROBOT)
    assert cached is not None and cached.stale is True
    assert cached.last_synced_at == 1000.0 and cached.snapshot.task_revision == 2

    now[0] = 1010.0
    cache.store(cache_frame(snapshot))
    refreshed = cache.get(ROBOT)
    assert refreshed is not None and refreshed.stale is False
    now[0] = 1100.0
    aged = cache.get(ROBOT)
    assert aged is not None and aged.stale is True


async def test_task_edit_commits_in_robot_database(tmp_path: Path) -> None:
    """The adapter reuses TaskStore; the revision guard comes from the robot's SQLite."""
    async with Database(tmp_path / "robot.db") as database:
        store = TaskStore(database, robot_id=ROBOT)
        await store.prepare()
        journal = AgentJournal(database, robot_id=ROBOT)
        await journal.prepare()
        connector = FakeConnector()
        agent = Agent(
            ROBOT,
            connector=connector,
            journal=journal,
            tasks=StoreTaskPort(store, robot_id=ROBOT),
            home=FakeHome(),
            maps=FakeMaps(),
            state=FakeState(),
            motion=FakeMotion(),
            heartbeat_ms=20,
            retry_delay_ms=10,
        )
        connector.add(FakeLink(epoch=1))
        runner = asyncio.ensure_future(agent.run())
        await until(lambda: agent.connected)
        created = datetime(2026, 10, 27, tzinfo=timezone.utc)
        body = {
            "task_id": "patrol",
            "map_id": MAP.map_id,
            "reference_revision": MAP.reference_revision,
            "waypoint_ids": ["wp-1"],
            "schedule": {"kind": "cron", "expression": "0 8 * * *", "timezone": "Asia/Shanghai"},
            "timezone": "Asia/Shanghai",
            "enabled": True,
            "created_at": created.isoformat(),
        }
        await agent.dispatch(operation("task.create", "op-create", body))
        stored = await store.get("patrol")
        assert stored is not None and stored.revision == 1 and stored.enabled is True

        await agent.dispatch(
            operation(
                "task.enable",
                "op-off",
                {"task_id": "patrol", "enabled": False},
                expected_revision=1,
            )
        )
        stored = await store.get("patrol")
        assert stored is not None and stored.revision == 2 and stored.enabled is False

        with pytest.raises(DomainError) as caught:
            await agent.dispatch(
                operation(
                    "task.enable",
                    "op-stale",
                    {"task_id": "patrol", "enabled": True},
                    expected_revision=1,
                )
            )
        assert caught.value.code is ErrorCode.CONFLICT
        stored = await store.get("patrol")
        assert stored is not None and stored.enabled is False and stored.revision == 2
        assert isinstance(stored, TaskDefinition) and isinstance(stored.schedule, Schedule)
        agent.request_shutdown()
        await asyncio.wait_for(runner, timeout=2)


async def test_shutdown_disables_motion_with_the_link_epoch(rig: Rig) -> None:
    task = await start(rig, FakeLink(epoch=7))
    await finish(task, rig)
    assert rig.motion.events[-3:] == ["disable:7", "exit", "close"]


def task_body(task_id: str = "patrol") -> dict[str, object]:
    return {
        "task_id": task_id,
        "map_id": MAP.map_id,
        "reference_revision": MAP.reference_revision,
        "waypoint_ids": ["wp-1"],
        "schedule": {"kind": "cron", "expression": "0 8 * * *", "timezone": "Asia/Shanghai"},
        "timezone": "Asia/Shanghai",
        "enabled": True,
        "created_at": datetime(2026, 10, 27, tzinfo=timezone.utc).isoformat(),
    }


@dataclass
class StoreRig:
    agent: Agent
    store: TaskStore
    journal: AgentJournal
    state: FakeState
    runner: asyncio.Task[None]
    database: Database
    connector: FakeConnector
    first: FakeLink


@pytest.fixture
async def store_rig(tmp_path: Path) -> AsyncIterator[StoreRig]:
    async with Database(tmp_path / "robot.db") as database:
        store = TaskStore(database, robot_id=ROBOT)
        await store.prepare()
        journal = AgentJournal(database, robot_id=ROBOT)
        await journal.prepare()
        first = FakeLink(epoch=1)
        connector = FakeConnector(first)
        state = FakeState(runnable_task_ids=("patrol", "other"))
        agent = Agent(
            ROBOT,
            connector=connector,
            journal=journal,
            tasks=StoreTaskPort(store, robot_id=ROBOT),
            home=FakeHome(),
            maps=FakeMaps(),
            state=state,
            motion=FakeMotion(),
            heartbeat_ms=20,
            retry_delay_ms=10,
        )
        runner = asyncio.ensure_future(agent.run())
        await until(lambda: agent.connected)
        yield StoreRig(agent, store, journal, state, runner, database, connector, first)
        agent.request_shutdown()
        await asyncio.wait_for(runner, timeout=2)


async def test_task_delete_disables_keeps_the_row_and_hides_it(store_rig: StoreRig) -> None:
    agent, store, journal = store_rig.agent, store_rig.store, store_rig.journal
    await agent.dispatch(operation("task.create", "op-create", task_body()))
    result = await agent.dispatch(
        operation("task.delete", "op-del", {"task_id": "patrol"}, expected_revision=1)
    )
    assert result.status is OperationStatus.SUCCEEDED
    kept = await store.get("patrol")
    assert kept is not None and kept.enabled is False and kept.revision == 2
    assert await journal.deleted_task_ids() == frozenset({"patrol"})
    snapshot = await agent.publish_snapshot(ROBOT)
    assert snapshot.runnable_task_ids == ("other",)

    with pytest.raises(DomainError) as caught:
        await agent.dispatch(
            operation(
                "task.enable",
                "op-back",
                {"task_id": "patrol", "enabled": True},
                expected_revision=2,
            )
        )
    assert caught.value.code is ErrorCode.CONFLICT
    stored = await store.get("patrol")
    assert stored is not None and stored.enabled is False


async def test_task_delete_wrong_revision_or_missing_task_is_a_conflict(
    store_rig: StoreRig,
) -> None:
    agent, store, journal = store_rig.agent, store_rig.store, store_rig.journal
    await agent.dispatch(operation("task.create", "op-create", task_body()))
    with pytest.raises(DomainError) as stale:
        await agent.dispatch(
            operation("task.delete", "op-stale", {"task_id": "patrol"}, expected_revision=5)
        )
    assert stale.value.code is ErrorCode.CONFLICT
    with pytest.raises(DomainError) as missing:
        await agent.dispatch(
            operation("task.delete", "op-none", {"task_id": "ghost"}, expected_revision=1)
        )
    assert missing.value.code is ErrorCode.CONFLICT
    kept = await store.get("patrol")
    assert kept is not None and kept.enabled is True and kept.revision == 1
    assert await journal.deleted_task_ids() == frozenset()


async def test_task_delete_rolls_back_if_the_tombstone_fails(store_rig: StoreRig) -> None:
    agent, store, journal = store_rig.agent, store_rig.store, store_rig.journal
    await agent.dispatch(operation("task.create", "op-create", task_body()))
    async with store_rig.database.write_lock:
        connection = store_rig.database.connection
        await connection.execute(
            """
            CREATE TRIGGER reject_tombstone BEFORE INSERT ON agent_deleted_task
            BEGIN SELECT RAISE(ABORT, 'tombstone write failed'); END
            """
        )
        await connection.commit()

    with pytest.raises(DomainError) as caught:
        await agent.dispatch(
            operation("task.delete", "op-del", {"task_id": "patrol"}, expected_revision=1)
        )
    assert caught.value.code is ErrorCode.OPERATION_UNKNOWN
    kept = await store.get("patrol")
    assert kept is not None and kept.enabled and kept.revision == 1
    assert await journal.deleted_task_ids() == frozenset()
    entry = await journal.get("op-del")
    assert entry is not None and entry.status is OperationStatus.NEEDS_REVIEW


async def test_reconnect_hides_deleted_task_and_preserves_snapshot_revision(
    store_rig: StoreRig, monkeypatch: pytest.MonkeyPatch
) -> None:
    agent, store = store_rig.agent, store_rig.store
    collect = store_rig.state.collect

    async def collect_with_stored_tasks():
        state = await collect()
        tasks = await store.list_tasks()
        return replace(
            state,
            task_revision=sum(task.revision for task in tasks),
            tasks=tuple(TaskSummary(task.task_id, task.revision, task.enabled) for task in tasks),
        )

    monkeypatch.setattr(store_rig.state, "collect", collect_with_stored_tasks)
    await agent.dispatch(operation("task.create", "op-create", task_body()))
    await agent.dispatch(operation("task.create", "op-other", task_body("other")))
    before = await agent.publish_snapshot(ROBOT)
    assert {item.task_id for item in before.tasks} == {"patrol", "other"}
    command = operation("task.delete", "op-del", {"task_id": "patrol"}, expected_revision=1)
    assert (await agent.dispatch(command)).status is OperationStatus.SUCCEEDED
    assert (await agent.dispatch(command)).status is OperationStatus.SUCCEEDED

    store_rig.first.drop()
    await until(lambda: not agent.connected)
    second = FakeLink(epoch=2)
    store_rig.connector.add(second)
    await until(lambda: len(second.snapshots) == 1)
    snapshot = second.snapshots[0]
    assert snapshot.tasks == (TaskSummary("other", 1, True),)
    assert snapshot.runnable_task_ids == ("other",)
    assert snapshot.task_revision == before.task_revision + 1


@pytest.mark.parametrize("available", [False, True])
async def test_snapshot_keeps_revision_and_tombstones_from_one_task_cut(
    store_rig: StoreRig, monkeypatch: pytest.MonkeyPatch, available: bool
) -> None:
    from vehicle_manager.agent.local_adapters import IpcState
    from vehicle_manager.agent.production import SnapshotState
    from vehicle_manager.storage.domain_bindings import WaypointStore

    class RuntimeClient:
        async def request(self, kind: str, **fields: Any) -> dict[str, Any]:
            if not available:
                raise OSError("robot state unavailable")
            assert kind == "state.get"
            return {
                "v": 1,
                "ok": True,
                "sampled_at": time.monotonic(),
                "localized": False,
                "safety_clear": True,
                "manual_driving": False,
                "map_id": MAP.map_id,
                "reference_revision": MAP.reference_revision,
                "execution_status": "idle",
            }

    agent = store_rig.agent
    await agent.dispatch(operation("task.create", "op-create", task_body()))
    waypoints = WaypointStore(store_rig.database, robot_id=ROBOT)
    await waypoints.prepare()
    production = SnapshotState(
        IpcState(LocalClient(FixtureTransport(RuntimeClient()))), store_rig.store, waypoints
    )
    captured = asyncio.Event()
    resume = asyncio.Event()

    async def pause_after_collect():
        state = await production.collect()
        captured.set()
        await resume.wait()
        return state

    monkeypatch.setattr(store_rig.state, "collect", pause_after_collect)
    pending = asyncio.create_task(agent.publish_snapshot(ROBOT))
    try:
        await asyncio.wait_for(captured.wait(), timeout=1)
        command = operation("task.delete", "op-del", {"task_id": "patrol"}, expected_revision=1)
        assert (await agent.dispatch(command)).status is OperationStatus.SUCCEEDED
    finally:
        resume.set()
    before = await pending
    assert before.execution_status == ("idle" if available else "unavailable")
    assert before.task_revision == 1
    assert before.tasks == (TaskSummary("patrol", 1, True, "patrol"),)

    monkeypatch.setattr(store_rig.state, "collect", production.collect)
    after = await agent.publish_snapshot(ROBOT)
    assert after.task_revision == 2
    assert after.tasks == ()


async def test_task_delete_is_robot_scoped(store_rig: StoreRig) -> None:
    await store_rig.agent.dispatch(operation("task.create", "op-create", task_body()))
    foreign = TaskStore(store_rig.database, robot_id="other-robot")
    await foreign.prepare()
    with pytest.raises(DomainError) as caught:
        await foreign.delete("patrol", 1, operation_id="other-delete")
    assert caught.value.code is ErrorCode.CONFLICT
    current = await store_rig.store.get("patrol")
    assert current is not None and current.enabled and current.revision == 1
    assert await store_rig.journal.deleted_task_ids() == frozenset()


class CachingLink(FakeLink):
    """A link whose far end is a SnapshotCache, as the relay's Hub is."""

    def __init__(self, epoch: int, cache: SnapshotCache) -> None:
        super().__init__(epoch)
        self.cache = cache

    async def send_snapshot(self, snapshot: Any) -> None:
        await super().send_snapshot(snapshot)
        self.cache.store(cache_frame(snapshot))


async def idle_agent(tmp_path: Path, link: FakeLink, state: FakeState, **extra: Any) -> Agent:
    database = await Database(tmp_path / "robot.db").__aenter__()
    journal = AgentJournal(database, robot_id=ROBOT)
    try:
        await journal.prepare()
    except BaseException:
        await database.__aexit__(None, None, None)
        raise

    async def cleanup() -> None:
        await database.__aexit__(None, None, None)

    return Agent(
        ROBOT,
        connector=FakeConnector(link),
        journal=journal,
        tasks=FakeTasks(),
        home=FakeHome(),
        maps=FakeMaps(),
        state=state,
        motion=FakeMotion(),
        heartbeat_ms=20,
        retry_delay_ms=10,
        cleanup=cleanup,
        **extra,
    )


async def test_idle_connected_robot_stays_fresh_past_stale_after(tmp_path: Path) -> None:
    cache = SnapshotCache(stale_after=0.3)
    link = CachingLink(1, cache)
    agent = await idle_agent(tmp_path, link, FakeState(), snapshot_seconds=0.05, state_poll_ms=20)
    runner = asyncio.ensure_future(agent.run())
    await until(lambda: agent.connected)
    for _ in range(4):
        await asyncio.sleep(0.2)  # no edit, no state change; the clock passes stale_after
        cached = cache.get(ROBOT)
        assert cached is not None
        assert cached.stale is False and cached.snapshot.connected is True
    agent.request_shutdown()
    await asyncio.wait_for(runner, timeout=2)
    # Offline still becomes stale, once the robot stops refreshing and the cache is told.
    cache.mark_offline(ROBOT)
    gone = cache.get(ROBOT)
    assert gone is not None and gone.stale is True and gone.snapshot.connected is False
    await asyncio.sleep(0.4)
    assert cache.get(ROBOT) is not None and cache.get(ROBOT).stale is True  # type: ignore[union-attr]


@pytest.mark.parametrize("failure", [OSError, asyncio.TimeoutError])
async def test_failed_collect_does_not_end_the_keepalive(
    tmp_path: Path, failure: type[Exception]
) -> None:
    class FlakyState(FakeState):
        async def collect(self) -> Any:
            if self.calls == 1:  # the first collect (the connect publish) already succeeded
                self.calls += 1
                raise failure("state port gone")  # a fresh instance: no traceback is kept
            return await super().collect()

    cache = SnapshotCache(stale_after=0.3)
    link = CachingLink(1, cache)
    state = FlakyState()
    agent = await idle_agent(tmp_path, link, state, snapshot_seconds=0.05, state_poll_ms=20)
    runner = asyncio.ensure_future(agent.run())
    try:
        await until(lambda: agent.connected)
        await until(lambda: state.calls >= 2)  # the failing collect has happened
        sent = len(link.snapshots)
        await until(lambda: len(link.snapshots) >= sent + 2)  # later snapshots still arrive
        for _ in range(3):
            await asyncio.sleep(0.2)  # past stale_after, with the link up
            cached = cache.get(ROBOT)
            assert cached is not None
            assert cached.stale is False and cached.snapshot.connected is True
    finally:
        agent.request_shutdown()
        await asyncio.wait_for(runner, timeout=2)


async def test_state_change_is_pushed_without_an_edit(tmp_path: Path) -> None:
    link = FakeLink(1)
    state = FakeState()
    agent = await idle_agent(tmp_path, link, state, snapshot_seconds=30.0, state_poll_ms=20)
    runner = asyncio.ensure_future(agent.run())
    await until(lambda: len(link.snapshots) == 1)
    await asyncio.sleep(0.15)
    assert len(link.snapshots) == 1  # nothing changed, so nothing is re-sent before the keepalive
    state.localized = False
    await until(lambda: len(link.snapshots) == 2)
    assert link.snapshots[1].localized is False
    state.execution_status = "navigating"
    await until(lambda: len(link.snapshots) == 3)
    assert link.snapshots[2].execution_status == "navigating"
    state.navigation_ready = True
    await until(lambda: len(link.snapshots) == 4)
    assert link.snapshots[3].navigation_ready is True
    agent.request_shutdown()
    await asyncio.wait_for(runner, timeout=2)


async def test_replay_of_needs_review_is_not_acknowledged_as_success(rig: Rig) -> None:
    link = FakeLink(epoch=1)
    task = await start(rig, link)
    rig.maps.gate = asyncio.Event()
    export = operation(
        "map.export",
        "op-review",
        {"map_id": MAP.map_id, "reference_revision": 3, "name": "export-1"},
    )
    link.inbox.put_nowait(export)
    await until(lambda: len(link.responses) == 1)  # the deadline passed
    assert link.responses[0].payload.ok is False
    assert link.responses[0].payload.error is ErrorCode.TIMEOUT

    link.inbox.put_nowait(export)
    await until(lambda: len(link.responses) == 2)
    retry = link.responses[1].payload
    assert retry.ok is False and retry.error is ErrorCode.OPERATION_UNKNOWN
    assert retry.status == "needs_review"
    assert rig.maps.calls == ["export"]

    link.inbox.put_nowait(operation("operation.query", "op-review"))
    await until(lambda: len(link.responses) == 3)
    queried = link.responses[2].payload
    assert queried.ok is True and queried.status == "needs_review"
    with pytest.raises(DomainError) as caught:
        await rig.agent.dispatch(export)
    assert caught.value.code is ErrorCode.OPERATION_UNKNOWN
    await finish(task, rig)


async def test_replay_of_a_running_operation_is_a_conflict(rig: Rig) -> None:
    link = FakeLink(epoch=1)
    task = await start(rig, link)
    rig.tasks.gate = asyncio.Event()
    edit = operation("task.create", "op-running", {"task_id": "t1"})
    link.inbox.put_nowait(edit)
    await until(lambda: len(rig.tasks.calls) == 1)
    link.inbox.put_nowait(edit)
    await until(lambda: len(link.responses) == 1)
    duplicate = link.responses[0].payload
    assert duplicate.ok is False and duplicate.error is ErrorCode.CONFLICT
    assert duplicate.status == "running"
    assert len(rig.tasks.calls) == 1

    link.inbox.put_nowait(operation("operation.query", "op-running"))
    await until(lambda: len(link.responses) == 2)
    assert link.responses[1].payload.ok is True and link.responses[1].payload.status == "running"

    rig.tasks.gate.set()
    await until(lambda: len(link.responses) == 3)
    done = link.responses[2].payload
    assert done.ok is True and done.status == "succeeded" and done.operation_id == "op-running"
    link.inbox.put_nowait(edit)
    await until(lambda: len(link.responses) == 4)
    assert link.responses[3].payload.ok is True and link.responses[3].payload.status == "succeeded"
    await finish(task, rig)


async def test_failed_heartbeat_closes_session_and_forces_reconnect(rig: Rig) -> None:
    from vehicle_manager.agent.connection import HeartbeatFrame

    class BrokenLink(FakeLink):
        async def send_heartbeat(self) -> None:
            raise ConnectionError("half open")

        async def close(self) -> None:
            await super().close()
            self.drop()

    link = BrokenLink(epoch=1)
    replacement = FakeLink(epoch=2)
    rig.connector.add(link)
    rig.connector.add(replacement)
    task = asyncio.create_task(rig.agent.run())
    try:
        await until(lambda: link.closed)
        await until(lambda: rig.agent.connected and rig.agent._epoch == 2)
        assert rig.agent.connected
        replacement.inbox.put_nowait(HeartbeatFrame(ROBOT))
        await until(lambda: replacement.inbox.empty())
        assert "disable:1" in rig.motion.events
    finally:
        await finish(task, rig)


async def test_slow_snapshot_does_not_block_heartbeat_reply(tmp_path: Path) -> None:
    from vehicle_manager.agent.connection import HeartbeatFrame

    class SlowState(FakeState):
        async def collect(self) -> Any:
            await asyncio.Event().wait()
            return await super().collect()

    link = FakeLink(1)
    agent = await idle_agent(tmp_path, link, SlowState())
    task = asyncio.create_task(agent.run())
    try:
        await until(lambda: agent.connected)
        link.inbox.put_nowait(HeartbeatFrame(ROBOT))
        await until(lambda: link.inbox.empty(), timeout=0.5)
    finally:
        agent.request_shutdown()
        await asyncio.wait_for(task, 2)


async def test_disconnect_cancels_inflight_old_epoch_operations(rig: Rig, monkeypatch) -> None:
    closing = asyncio.Event()
    persist = asyncio.Event()
    original_finish = rig.journal.finish

    async def gated_finish(*args, **kwargs):
        closing.set()
        await persist.wait()
        return await original_finish(*args, **kwargs)

    monkeypatch.setattr(rig.journal, "finish", gated_finish)
    link = FakeLink(epoch=1)
    task = await start(rig, link)
    try:
        rig.maps.gate = asyncio.Event()
        link.inbox.put_nowait(
            operation(
                "map.export",
                "old-export",
                {"map_id": MAP.map_id, "reference_revision": 3, "name": "export"},
            )
        )
        await until(lambda: bool(rig.maps.calls))
        inflight = set(rig.agent._inflight)
        assert inflight
        link.drop()
        await asyncio.wait_for(closing.wait(), timeout=2)
        # Cancellation must revoke the old link before waiting for journal I/O.
        assert not rig.agent.connected
        assert any(not operation.done() for operation in inflight)
        persist.set()
        _, pending = await asyncio.wait(inflight, timeout=2)
        assert not pending
        # A regular map timeout returns an error response, rather than cancelling
        # the task. It must not satisfy this disconnect assertion.
        assert all(operation.cancelled() for operation in inflight)
        assert not rig.agent._inflight
        entry = await rig.journal.get("old-export")
        assert entry is not None and entry.status is OperationStatus.NEEDS_REVIEW
        assert entry.error is None
    finally:
        persist.set()
        await finish(task, rig)


async def test_overload_bounds_work_and_reserves_stop_capacity(rig: Rig) -> None:
    from vehicle_manager.agent.main import MAX_INFLIGHT

    link = FakeLink(epoch=1)
    release = asyncio.Event()

    async def held(link: FakeLink, envelope: Any) -> None:
        await release.wait()

    rig.agent._answer = held  # type: ignore[method-assign]
    try:
        for seq in range(MAX_INFLIGHT):
            rig.agent._accept(link, operation("task.create", f"op-{seq}"))
        rig.agent._accept(link, stop())
        assert len(rig.agent._inflight) == MAX_INFLIGHT + 1
        for _ in range(500):
            with pytest.raises(ConnectionError):
                rig.agent._accept(link, operation("task.create", "overflow"))
        assert len(rig.agent._inflight) == MAX_INFLIGHT + 1
    finally:
        release.set()
        await asyncio.gather(*rig.agent._inflight, return_exceptions=True)


async def test_heartbeat_survives_full_work_slots_before_overload_closes_session(rig: Rig) -> None:
    from vehicle_manager.agent.connection import HeartbeatFrame
    from vehicle_manager.agent.main import MAX_INFLIGHT

    link = FakeLink(epoch=1)
    release = asyncio.Event()

    async def held(link: FakeLink, envelope: Any) -> None:
        await release.wait()

    rig.agent._answer = held  # type: ignore[method-assign]
    task = await start(rig, link)
    try:
        for seq in range(MAX_INFLIGHT):
            link.inbox.put_nowait(operation("task.create", f"load-{seq}"))
        link.inbox.put_nowait(stop())
        link.inbox.put_nowait(HeartbeatFrame(ROBOT))
        await until(lambda: link.inbox.empty())
        assert len(rig.agent._inflight) <= MAX_INFLIGHT + 1
        link.inbox.put_nowait(operation("task.create", "overload"))
        await until(lambda: link.closed)
        assert "disable:1" in rig.motion.events
    finally:
        release.set()
        await finish(task, rig)


async def test_agent_release_is_bounded_for_stubborn_cleanup(rig: Rig) -> None:
    release = asyncio.Event()

    async def stubborn_cleanup() -> None:
        while not release.is_set():
            try:
                await release.wait()
            except asyncio.CancelledError:
                pass

    rig.agent._cleanup = stubborn_cleanup
    task = asyncio.create_task(rig.agent._release())
    try:
        done, _ = await asyncio.wait({task}, timeout=1.5)
        assert task in done
        assert rig.agent.runtime_failed
    finally:
        release.set()
        await task


async def test_control_acquire_ignores_browser_clock(rig: Rig) -> None:
    link = FakeLink(epoch=1)
    task = await start(rig, link)
    try:
        request = simple("control.acquire", seq=1)
        request.expires_at = 1.0
        rig.agent._admit(request)
    finally:
        await finish(task, rig)


async def test_recovery_after_five_failed_attempts_preserves_ros_adapter(rig: Rig) -> None:
    from vehicle_manager.agent.connection import HeartbeatFrame

    links = [FakeLink(epoch) for epoch in range(1, 8)]
    for bad in links[1:6]:
        bad.drop()
    for link in links:
        rig.connector.add(link)

    task = asyncio.create_task(rig.agent.run())
    try:
        await until(lambda: rig.agent.connected)
        links[0].inbox.put_nowait(HeartbeatFrame(ROBOT))
        await until(lambda: links[0].inbox.empty())
        links[0].drop()
        await until(lambda: all(bad.closed for bad in links[:6]))
        assert "exit" not in rig.motion.events
        await until(lambda: rig.agent._epoch == 7)
        links[6].inbox.put_nowait(HeartbeatFrame(ROBOT))
        await until(lambda: links[6].inbox.empty())
        assert rig.agent.connection_epoch == 7
        assert "exit" not in rig.motion.events
    finally:
        await finish(task, rig)


async def test_unconfigured_video_offer_does_not_close_the_agent_link(rig: Rig) -> None:
    from senior_contracts.wire import SdpPayload, VideoEnvelope, VideoSdpEnvelope

    class VideoLink(FakeLink):
        video: asyncio.Queue[VideoEnvelope]

        def __init__(self) -> None:
            super().__init__(epoch=1)
            self.video = asyncio.Queue()

        async def send_video(self, envelope: VideoEnvelope) -> None:
            await self.video.put(envelope)

    link = VideoLink()
    task = await start(rig, link)
    try:
        link.inbox.put_nowait(
            VideoSdpEnvelope(
                v=1,
                type="video.offer",
                robot_id=ROBOT,
                session_id="viewer",
                request_id="offer",
                seq=1,
                connection_epoch=1,
                expires_at=time.time() + 5,
                payload=SdpPayload(sdp="v=0"),
            )
        )
        result = await asyncio.wait_for(link.video.get(), 0.5)
        assert result.type == "video.close"
        assert result.session_id == "viewer"
        assert rig.agent.connected
    finally:
        await finish(task, rig)


async def test_navigation_readiness_roundtrip_and_stale_cache(rig: Rig) -> None:
    task = await start(rig, FakeLink(epoch=1))
    try:
        current = await rig.agent.publish_snapshot(ROBOT)

        def frame(snapshot: RobotSnapshot, *, stale: bool = False) -> SnapshotEnvelope:
            return snapshot_envelope(
                snapshot,
                robot_id=ROBOT,
                session_id="session-1",
                connection_epoch=1,
                request_id="snap-ready",
                seq=1,
                expires_at=9e9,
                stale=stale,
            )

        legacy = frame(current)
        assert "navigation_ready" not in legacy.model_dump()["payload"]
        relayed_legacy = SnapshotEnvelope.model_validate_json(legacy.model_dump_json())
        assert snapshot_from_envelope(relayed_legacy).navigation_ready is None
        for ready in (False, True):
            rig.state.navigation_ready = ready
            live = await rig.agent.publish_snapshot(ROBOT)
            wire = frame(live)
            assert wire.model_dump()["payload"]["navigation_ready"] is ready
            decoded = SnapshotEnvelope.model_validate_json(wire.model_dump_json())
            relayed = snapshot_from_envelope(decoded)
            assert relayed.navigation_ready is ready
            assert frame(relayed, stale=True).model_dump()["payload"]["navigation_ready"] is False

        invalid = frame(live).model_dump()
        for value in ("true", 1, None):
            invalid["payload"]["navigation_ready"] = value
            with pytest.raises(ValidationError):
                SnapshotEnvelope.model_validate(invalid)
    finally:
        await finish(task, rig)


@pytest.fixture
async def snapshot_polls(tmp_path, monkeypatch, request):
    import importlib
    from types import SimpleNamespace

    from senior_contracts.wire import RobotPosePayload, ScanPointPayload

    main = importlib.import_module("vehicle_manager.agent.main")
    actual_asyncio = asyncio
    now = [0.0]
    sleeps = asyncio.Queue()
    initial_failure = getattr(request, "param", None)

    class GeometryState(FakeState):
        def __init__(self):
            super().__init__()
            self.pose = RobotPosePayload(x=0.0, y=0.0, yaw=0.0)
            self.points = [ScanPointPayload(x=1.0, y=2.0)]
            self.reason = None
            self.generation = "live-generation"
            self.grid_id = None
            self.hold = None
            self.entered = asyncio.Event()
            self.initial_failed = False

        async def collect(self):
            if initial_failure == "collect" and not self.initial_failed:
                self.initial_failed = True
                raise OSError("initial source unavailable")
            value = replace(
                await super().collect(),
                robot_pose=self.pose,
                scan_points=tuple(self.points),
                navigation_block_reason=self.reason,
                map_generation=self.generation,
                map_grid_id=self.grid_id,
            )
            if self.hold is not None:
                hold, self.hold = self.hold, None
                self.entered.set()
                await hold.wait()
            return value

    class TimedLink(FakeLink):
        def __init__(self, epoch):
            super().__init__(epoch)
            self.sent_at = []
            self.initial_failed = False

        async def send_snapshot(self, snapshot):
            assert not self.closed
            if initial_failure == "send" and not self.initial_failed:
                self.initial_failed = True
                raise OSError("initial send unavailable")
            self.sent_at.append(now[0])
            await super().send_snapshot(snapshot)

    class ControlledAsyncio:
        def __getattr__(self, name):
            return getattr(actual_asyncio, name)

        def get_running_loop(self):
            return SimpleNamespace(time=lambda: now[0])

        async def sleep(self, delay):
            assert delay == 0.25
            future = actual_asyncio.get_running_loop().create_future()
            sleeps.put_nowait(future)
            await future
            now[0] += delay

    state, link = GeometryState(), TimedLink(1)
    agent = await idle_agent(tmp_path, link, state)
    agent._link, agent._epoch = link, link.epoch
    monkeypatch.setattr(main, "asyncio", ControlledAsyncio())
    task = asyncio.create_task(agent._keep_snapshot_fresh(link))
    tasks = [task]
    pending = await asyncio.wait_for(sleeps.get(), 1)

    async def tick():
        nonlocal pending
        pending.set_result(None)
        pending = await asyncio.wait_for(sleeps.get(), 1)

    async def resume():
        pending.set_result(None)

    try:
        yield SimpleNamespace(
            agent=agent,
            link=link,
            state=state,
            task=task,
            tick=tick,
            resume=resume,
            sleeps=sleeps,
            tasks=tasks,
            new_link=TimedLink,
        )
    finally:
        for running in tasks:
            running.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        agent._link = None
        await agent._cleanup()


@pytest.mark.parametrize(
    "change", ["pose", "laser", "reason", "pose-none", "laser-clear", "generation"]
)
async def test_perception_change_pushes_at_the_next_existing_poll(snapshot_polls, change):
    from senior_contracts.wire import RobotPosePayload

    runtime = snapshot_polls
    assert len(runtime.link.snapshots) == 1
    if change == "pose":
        runtime.state.pose = RobotPosePayload(x=0.1, y=0.0, yaw=0.0)
    elif change == "laser":
        runtime.state.points[0].x = 3.0
    elif change == "reason":
        runtime.state.reason = "sensor evidence unavailable"
    elif change == "pose-none":
        runtime.state.pose = None
    elif change == "laser-clear":
        runtime.state.points.clear()
    else:
        runtime.state.generation = "replacement-generation"
        runtime.state.pose = None
        runtime.state.points.clear()
    await runtime.tick()
    assert len(runtime.link.snapshots) == 2
    assert runtime.link.sent_at == [0.0, 0.25]
    await runtime.tick()
    assert len(runtime.link.snapshots) == 2


async def test_snapshot_change_key_does_not_alias_mutable_producer_geometry(snapshot_polls):
    runtime = snapshot_polls
    runtime.state.pose.x = 0.1
    await runtime.tick()
    assert len(runtime.link.snapshots) == 2
    runtime.state.pose.x = 0.2
    await runtime.tick()
    assert len(runtime.link.snapshots) == 3
    runtime.state.points[0].y = 4.0
    await runtime.tick()
    assert len(runtime.link.snapshots) == 4
    runtime.state.points[0].y = 5.0
    await runtime.tick()
    assert len(runtime.link.snapshots) == 5


async def test_unchanged_geometry_keeps_the_existing_two_second_keepalive(snapshot_polls):
    runtime = snapshot_polls
    for _ in range(7):
        await runtime.tick()
        assert len(runtime.link.snapshots) == 1
    await runtime.tick()
    assert runtime.link.sent_at == [0.0, 2.0]
    for _ in range(7):
        await runtime.tick()
    assert len(runtime.link.snapshots) == 2
    await runtime.tick()
    assert runtime.link.sent_at == [0.0, 2.0, 4.0]


async def test_rapid_geometry_changes_coalesce_to_one_snapshot_per_existing_poll(snapshot_polls):
    runtime = snapshot_polls
    for step in range(1, 9):
        before = len(runtime.link.snapshots)
        for value in range(100):
            runtime.state.pose.x = step + value / 1000
            runtime.state.points[0].x = value / 1000
        assert len(runtime.link.snapshots) == before
        await runtime.tick()
        assert len(runtime.link.snapshots) == before + 1
        assert runtime.link.snapshots[-1].robot_pose.x == step + 0.099
    assert runtime.link.sent_at == [index * 0.25 for index in range(9)]
    assert runtime.state.calls == 9  # one initial collect and exactly one per existing poll


async def test_retired_epoch_collect_cannot_send_or_revive_old_geometry(snapshot_polls):
    from senior_contracts.wire import RobotPosePayload

    runtime = snapshot_polls
    runtime.state.hold = asyncio.Event()
    release = runtime.state.hold
    await runtime.resume()
    await asyncio.wait_for(runtime.state.entered.wait(), 1)
    await runtime.link.close()
    replacement = runtime.new_link(2)
    runtime.agent._link, runtime.agent._epoch = replacement, replacement.epoch
    runtime.state.pose = RobotPosePayload(x=9.0, y=0.0, yaw=0.0)
    release.set()
    await asyncio.wait_for(runtime.task, 1)
    assert len(runtime.link.snapshots) == 1
    assert replacement.snapshots == []
    fresh = asyncio.create_task(runtime.agent._keep_snapshot_fresh(replacement))
    runtime.tasks.append(fresh)
    await asyncio.wait_for(runtime.sleeps.get(), 1)
    assert len(replacement.snapshots) == 1
    assert replacement.snapshots[0].robot_pose.x == 9.0
    assert len(runtime.link.snapshots) == 1


@pytest.mark.parametrize("snapshot_polls", ["collect", "send"], indirect=True)
async def test_initial_snapshot_failure_retries_at_first_successful_poll(snapshot_polls):
    runtime = snapshot_polls
    assert runtime.link.snapshots == []
    await runtime.tick()
    assert len(runtime.link.snapshots) == 1
    assert runtime.link.sent_at == [0.25]
    await runtime.tick()
    assert len(runtime.link.snapshots) == 1


@pytest.mark.parametrize("initially_connected", [True, False])
async def test_public_snapshot_collect_cannot_cross_connection_epoch(
    snapshot_polls,
    initially_connected,
):
    from senior_contracts.wire import RobotPosePayload

    runtime = snapshot_polls
    if not initially_connected:
        runtime.agent._link, runtime.agent._epoch = None, 0
    runtime.state.hold = asyncio.Event()
    release = runtime.state.hold
    pending = asyncio.create_task(runtime.agent.publish_snapshot(ROBOT))
    await asyncio.wait_for(runtime.state.entered.wait(), 1)
    replacement = runtime.new_link(2)
    runtime.agent._link, runtime.agent._epoch = replacement, replacement.epoch
    runtime.state.pose = RobotPosePayload(x=9.0, y=0.0, yaw=0.0)
    release.set()
    old = await asyncio.wait_for(pending, 1)
    assert (
        old.robot_pose.x == 0.0
    )  # Return the collected value, without publishing it across epochs.
    assert len(runtime.link.snapshots) == 1
    assert replacement.snapshots == []
    fresh = await runtime.agent.publish_snapshot(ROBOT)
    assert fresh.robot_pose.x == 9.0
    assert replacement.snapshots == [fresh]
    assert len(runtime.link.snapshots) == 1


async def test_public_snapshot_offline_collect_remains_available_without_sending(snapshot_polls):
    runtime = snapshot_polls
    runtime.agent._link, runtime.agent._epoch = None, 0
    snapshot = await runtime.agent.publish_snapshot(ROBOT)
    assert snapshot.connected is False
    assert snapshot.robot_pose.x == 0.0
    assert len(runtime.link.snapshots) == 1


async def test_delayed_replies_preserve_send_cadence_and_connection(monkeypatch) -> None:
    from heartbeat_test_support import HeartbeatClock, RelaySocket, relay_hub
    from vehicle_manager.agent.connection import HeartbeatFrame
    from vehicle_manager.agent.production_bindings import WebSocketLink

    clock = HeartbeatClock(monkeypatch)
    hub = relay_hub(monkeypatch, clock)
    socket = RelaySocket(hub, ROBOT)
    link = WebSocketLink(socket, ROBOT, 1, clock=clock.monotonic)
    try:
        for now in [10.0, 11.0, 12.0]:
            clock.advance(now)
            await link.send_heartbeat()
        requests = [frame for frame in socket.sent if frame["type"] == "heartbeat.request"]
        assert len(requests) == 3 and len({frame["nonce"] for frame in requests}) == 3
        # Every receipt is three seconds late, across the first request's old deadline.
        for now in [13.0, 14.0, 15.0]:
            clock.advance(now)
            assert await link.recv() == HeartbeatFrame(ROBOT)
            await link.send_heartbeat()
            hub.expire_stale_agent(socket.connection)
            assert hub.is_online(ROBOT) and not socket.closed
    finally:
        await link.close()


async def test_learning_request_returns_only_original_start_receipt_without_journal_action(
    rig, monkeypatch
):
    from unittest.mock import AsyncMock

    from senior_contracts.learning import LearningStartReceipt
    from senior_contracts.wire import LearningStartEnvelope

    response = LearningStartReceipt(
        start_request_id="calibration", attempt_id="a" * 32, state="accepted"
    )
    callback = AsyncMock(return_value=response)
    monkeypatch.setattr(rig.motion, "learning", callback, raising=False)
    link = FakeLink(epoch=1)
    task = await start(rig, link)
    try:
        command = LearningStartEnvelope(
            v=1,
            type="learning.start",
            robot_id=ROBOT,
            session_id="operator",
            connection_epoch=1,
            controller_generation=2,
            request_id="calibration",
            seq=1,
            expires_at=time.time() + 5.0,
            payload={"expected_active_revision": 0, "expected_authority_id": None},
        )
        link.inbox.put_nowait(command)
        await until(lambda: bool(link.responses))
        assert link.responses[-1].payload.data == response
        assert link.responses[-1].request_id == "calibration"
        callback.assert_awaited_once()
        assert (
            callback.call_args.kwargs["deadline_steady"]
            > callback.call_args.kwargs["received_steady"]
        )
        assert await rig.journal.get("calibration") is None
    finally:
        await finish(task, rig)


async def test_grid_id_round_trips_and_pushes_only_when_changed(snapshot_polls):
    from senior_contracts.wire import SnapshotEnvelope

    runtime = snapshot_polls
    initial = cache_frame(runtime.link.snapshots[0])
    assert "map_grid_id" not in initial.payload.model_dump()
    assert '"map_grid_id"' not in initial.model_dump_json()
    await runtime.tick()
    assert len(runtime.link.snapshots) == 1
    for expected, grid_id in enumerate(("grid-1", "grid-2"), start=2):
        runtime.state.grid_id = grid_id
        await runtime.tick()
        assert len(runtime.link.snapshots) == expected
        sent = runtime.link.snapshots[-1]
        assert sent.map_grid_id == grid_id
        assert sent.map_generation == "live-generation"
        wire = cache_frame(sent)
        decoded = SnapshotEnvelope.model_validate_json(wire.model_dump_json())
        assert snapshot_from_envelope(decoded).map_grid_id == grid_id
        cache = SnapshotCache()
        cached = cache.store(decoded)
        assert cached.snapshot.map_grid_id == grid_id
        from cloud.snapshots import snapshot_envelope as cloud_envelope

        relayed = cloud_envelope(
            cached.snapshot,
            robot_id=ROBOT,
            session_id="cache",
            connection_epoch=1,
            request_id="snapshot",
            seq=0,
            expires_at=20.0,
        )
        assert relayed.payload.model_dump()["map_grid_id"] == grid_id
        await runtime.tick()
        assert len(runtime.link.snapshots) == expected
    runtime.state.grid_id = None
    await runtime.tick()
    assert len(runtime.link.snapshots) == 4
    assert '"map_grid_id"' not in cache_frame(runtime.link.snapshots[-1]).model_dump_json()


def test_named_summaries_roundtrip_through_cloud_cache() -> None:
    """N6: the existing strict envelope/cache path preserves Unicode and revisions."""
    from vehicle_manager.agent.snapshots import snapshot_from_envelope

    from vehicle_core.values import MapRef

    cache = SnapshotCache()
    snapshot = RobotSnapshot(
        robot_id=ROBOT,
        connected=True,
        localized=False,
        map_ref=MAP,
        home=None,
        task_revision=1,
        execution_status="idle",
        collected_at=time.time(),
        tasks=(TaskSummary("route-01", 1, True, name="东区巡检"),),
    )
    current = replace(
        snapshot,
        task_revision=2,
        tasks=(TaskSummary("route-01", 2, True, name="夜班巡检"),),
    )
    wire = cache_frame(current)
    decoded = SnapshotEnvelope.model_validate_json(wire.model_dump_json())
    cache.store(decoded)
    cached = cache.get(ROBOT)
    assert cached is not None
    restored = snapshot_from_envelope(
        decoded.model_copy(update={"payload": cached.snapshot}), map_reference=MapRef
    )
    assert restored.tasks == current.tasks
    raw = cache_frame(snapshot).model_dump()
    del raw["payload"]["tasks"][0]["name"]
    legacy = snapshot_from_envelope(SnapshotEnvelope.model_validate(raw), map_reference=MapRef)
    assert legacy.tasks[0].name is None
    assert "name" not in SnapshotEnvelope.model_validate(raw).model_dump()["payload"]["tasks"][0]


async def test_task_name_boundary_whitespace_store_to_wire(tmp_path: Path) -> None:
    """R1: persisted API output and strict wire share the frontend name boundary."""
    async with Database(tmp_path / "names.db") as database:
        store = TaskStore(database, robot_id=ROBOT)
        await store.prepare()
        port = StoreTaskPort(store, robot_id=ROBOT)
        with pytest.raises(ValidationError):
            TaskEditBody.model_validate({**task_body("blank"), "name": "\ufeff"})
        assert await store.get("blank") is None

        await port.create(TaskEditBody.model_validate({**task_body(), "name": "\u0085巡 检\u0085"}))
        saved = await store.get("patrol")
        assert saved is not None and saved.name == "巡 检"
        summary = TaskSummaryPayload(
            task_id=saved.task_id,
            name=saved.name,
            revision=saved.revision,
            enabled=saved.enabled,
        )
        assert TaskSummaryPayload.model_validate_json(summary.model_dump_json()).name == "巡 检"
        raw = summary.model_dump()
        for invalid in ("\ufeff",):
            with pytest.raises(ValidationError):
                TaskSummaryPayload.model_validate({**raw, "name": invalid})
        assert (
            TaskSummaryPayload.model_validate({**raw, "name": "\u0085巡 检\u0085"}).name == "巡 检"
        )


async def test_missing_update_task_id_is_failed_validation(tmp_path: Path) -> None:
    """Malformed input is rejected before a concrete request or journal entry exists."""
    from senior_contracts.wire import validate_envelope

    async with Database(tmp_path / "invalid-update.db") as database:
        store = TaskStore(database, robot_id=ROBOT)
        await store.prepare()
        journal = AgentJournal(database, robot_id=ROBOT)
        await journal.prepare()
        body = task_body()
        del body["task_id"]
        raw = json.dumps(
            {
                "v": 1,
                "type": "task.update",
                "robot_id": ROBOT,
                "session_id": "session",
                "connection_epoch": 1,
                "request_id": "invalid-update",
                "seq": 1,
                "expires_at": time.time() + 30,
                "payload": {"operation_id": "invalid-update", "expected_revision": 1, "body": body},
            }
        ).encode()
        for _ in range(2):
            with pytest.raises(ValueError, match="invalid envelope"):
                validate_envelope(raw, ROBOT)
            assert await journal.get("invalid-update") is None
            assert await store.list_tasks() == ()


def test_real_reference_provider_decodes_current_coverage_reason():
    from types import SimpleNamespace

    from senior_localization.live_mapping_reference import LiveMappingReference
    from vehicle_manager.agent.local_state import StateReply

    ref = LiveMappingReference(SimpleNamespace(task_motion_allowed=lambda **_: False))
    raw = ref.state("idle")
    assert raw.current_coverage_reason == "current_scan_unavailable"
    decoded = StateReply.model_validate(raw)
    assert decoded.current_coverage_reason == raw.current_coverage_reason


def test_real_q_replaces_preview_and_invalid_preserves_fixed():
    from types import SimpleNamespace

    from senior_mapping.navigation_bridge import NativeNavigationBridge
    from test_shared_scan import decode, message, reference

    ref = reference()
    fixed = replace(ref.grid(), cells=bytes([100, 0, 255]) + ref.grid().cells[3:])
    from vehicle_core.values import Pose2D

    ref.install("backend", fixed, "R1", "0", Pose2D(10.0, 0.0, 0.0), Pose2D(0.0, 0.0, 0.0))
    bridge = NativeNavigationBridge(SimpleNamespace(), ref, None)
    bridge.boot = "backend"
    outputs = []
    bridge._publish_transform = lambda stamp: None
    bridge._publish_current = lambda *args: outputs.append(args)
    wall = ref.grid()
    a, b = message(1, ranges=(2.0,)), message(2, ranges=(3.0,))
    bridge.observe_scan(decode(a), a.scan.capture)
    first = ref.state("idle")
    assert first.scan_layer.valid
    assert (
        first.scan_layer.source_id
        == "7d81dca4df98bff1b11b47a59f81b7f3918384f59a1ee56a5ad601d5dde7d942"
    )
    bridge.observe_scan(decode(b), b.scan.capture)
    second = ref.state("idle")
    assert second.scan_points != first.scan_points
    assert second.scan_layer.sequence == 2
    assert not second.navigation_ready
    assert len(outputs[-1][2]) == 1
    bridge.invalidate_current("invalid")
    assert ref.state("idle").scan_points == []
    assert ref.grid() is wall and list(wall.cells[:3]) == [100, 0, 255]


def current_q_provider():
    """Same qualified bridge/reference seam as S05, without starting ROS or services."""
    from types import SimpleNamespace

    from senior_mapping.navigation_bridge import NativeNavigationBridge
    from test_shared_scan import decode, message, reference

    ref = reference()
    bridge = NativeNavigationBridge(SimpleNamespace(), ref, None)
    bridge.boot = "backend"
    outputs = []
    bridge._publish_transform = lambda stamp: None
    bridge._publish_current = lambda *args: outputs.append(args)
    msg = message(ranges=(3.0,) * 2047 + (1.0,))
    msg.scan.angle_increment = 2 * 3.141592653589793 / 2048
    scan = decode(msg)
    bridge.observe_scan(scan, msg.scan.capture)
    return ref, bridge, scan, outputs


async def test_2048_full_q_96_angle_preview_and_final_provider_encoding(monkeypatch):
    import json

    from senior_robot.agent_adapter import AdapterCore
    from test_manual_wire import runtime
    from vehicle_manager.agent.local_state import StateReply

    from vehicle_core.ipc import _encode

    monkeypatch.setattr(time, "monotonic", lambda: 100.0)
    monkeypatch.setattr(time, "monotonic_ns", lambda: 100_000_000_000)
    ref, bridge, scan, outputs = current_q_provider()
    assert bridge._scan is scan and len(outputs[-1][2]) == 2048
    preview = ref.state("idle")
    assert preview.scan_layer.hit_count == 2048
    assert preview.scan_layer.preview_count == len(preview.scan_points) == 96
    assert outputs[-1][2][-1] == (preview.scan_points[-1].x, preview.scan_points[-1].y)
    selected_indices = [outputs[-1][2].index((p.x, p.y)) for p in preview.scan_points]
    assert [index * 96 // 2048 for index in selected_indices] == list(range(96))
    # Tail is the nearest raw hit in its bucket; all other raw ranges are 3m.
    assert outputs[-1][2][2027] != (preview.scan_points[-1].x, preview.scan_points[-1].y)

    def provider():
        result = ref.state("idle").model_dump(mode="json")
        result.update(
            runtime_observation={"status": "missing", "last_sampled_steady": None},
            motion_runtime=runtime(time.monotonic()).model_dump(),
            motion_runtime_version=1,
            manual_authority={"state": "prepared", "authority_id": "a" * 128},
            task_evidence_ready=False,
            navigation_block_reason="planner unavailable",
            route_progress={
                "execution_id": "route",
                "task_id": "task",
                "map_generation": "R1",
                "status": "starting",
            },
        )
        return StateReply.model_validate(result)

    core = AdapterCore(
        robot_id=ROBOT,
        submit=lambda *a: None,
        disconnect=lambda *a: None,
        request_exit=lambda: None,
        state_provider=provider,
        state_preview=ref.resize_preview,
        routes=object(),
        manual=lambda m: {},
    )
    reply = await core.handle({"v": 1, "type": "state.get"})
    StateReply.model_validate(reply)
    reply = reply.model_dump(mode="json")
    packet = _encode(reply)
    assert (
        len(packet) - 4
        == len(
            json.dumps(reply, separators=(",", ":"), allow_nan=False, ensure_ascii=True).encode()
        )
        <= 8192
    )
    assert reply["task_lifecycle_version"] == 2 and reply["manual_protocol_version"] == 1
    print(
        f"T6 fullQ={len(outputs[-1][2])} preview={len(reply['scan_points'])} "
        f"body={len(packet) - 4} packet={len(packet)}"
    )
    from types import SimpleNamespace
    from unittest.mock import AsyncMock

    from senior_contracts.wire import serialize_envelope, validate_frame
    from vehicle_manager.agent.local_adapters import IpcState
    from vehicle_manager.agent.snapshot_bindings import SnapshotState

    from vehicle_core.control_messages import ManualIntentRequest
    from vehicle_core.ipc import IpcServer, _read
    from vehicle_core.ipc_models import IpcRequest

    # Actual final answer and frame decoder in memory; no socket or service is started.
    server = IpcServer(Path("/tmp/t6-not-started.sock"), typed_handler=core.handle)

    class Client:
        async def exchange(self, request: IpcRequest) -> object:
            answer = await server._answer(request.model_dump(mode="json"))
            reader = asyncio.StreamReader()
            reader.feed_data(_encode(answer))
            reader.feed_eof()
            return await _read(reader)

        async def notify(self, request: ManualIntentRequest) -> None:
            raise AssertionError("this state fixture only supplies request replies")

        async def close(self) -> None:
            pass

    ipc = IpcState(LocalClient(Client()), clock=lambda: 100.0)
    state = await ipc.read()
    assert state.scan_layer.sequence == scan.key.sequence
    assert state.current_coverage_reason == ref.coverage_reason
    projection = SnapshotState(
        ipc,
        SimpleNamespace(snapshot_tasks=AsyncMock(return_value=((), frozenset()))),
        SimpleNamespace(home=AsyncMock(return_value=None)),
        clock=lambda: 100.0,
    )
    live = await projection.collect()
    framed = snapshot_envelope(
        RobotSnapshot(
            ROBOT,
            True,
            live.localized,
            live.map_ref,
            None,
            0,
            "idle",
            1.0,
            map_generation=live.map_generation,
            scan_layer=live.scan_layer,
            scan_points=live.scan_points,
        ),
        robot_id=ROBOT,
        session_id="agent",
        connection_epoch=1,
        request_id="q",
        seq=0,
        expires_at=60.0,
    )
    decoded = validate_frame(serialize_envelope(framed), ROBOT)
    assert decoded.payload.scan_layer.hit_count == 2048
    assert len(decoded.payload.scan_points) == 96


async def test_near_budget_final_reply_rebuckets_only_preview_and_preserves_safety(monkeypatch):
    import json

    from senior_contracts.navigation import RouteProgress
    from senior_robot.agent_adapter import AdapterCore
    from test_manual_wire import runtime
    from vehicle_manager.agent.local_state import StateReply

    from vehicle_core.ipc import _encode

    monkeypatch.setattr(time, "monotonic", lambda: 100.0)
    monkeypatch.setattr(time, "monotonic_ns", lambda: 100_000_000_000)
    ref, bridge, scan, outputs = current_q_provider()
    safety = dict(
        runtime_observation={"status": "missing", "last_sampled_steady": None},
        motion_runtime=runtime(time.monotonic()).model_dump(),
        motion_runtime_version=1,
        manual_authority={"state": "prepared", "authority_id": "车" * 550},
        task_evidence_ready=False,
        navigation_block_reason="planner unavailable",
        route_progress=RouteProgress(
            execution_id="route",
            task_id="task",
            map_generation="R1",
            status="starting",
        ).model_dump(mode="json"),
    )

    def provider():
        return StateReply.model_validate({**ref.state("idle").model_dump(mode="json"), **safety})

    core = AdapterCore(
        robot_id=ROBOT,
        submit=lambda *a: None,
        disconnect=lambda *a: None,
        request_exit=lambda: None,
        state_provider=provider,
        state_preview=ref.resize_preview,
        routes=object(),
        manual=lambda m: {},
    )
    unbounded = {
        **provider().model_dump(mode="json"),
        "task_lifecycle_version": 2,
        "manual_protocol_version": 1,
    }
    before = len(
        json.dumps(unbounded, separators=(",", ":"), allow_nan=False, ensure_ascii=True).encode()
    )
    assert before > 8192
    reply = await core.handle({"v": 1, "type": "state.get"})
    StateReply.model_validate(reply)
    reply = reply.model_dump(mode="json")
    packet = _encode(reply)
    count = reply["scan_layer"]["preview_count"]
    assert 0 < count < 96
    selected_indices = [outputs[-1][2].index((p["x"], p["y"])) for p in reply["scan_points"]]
    assert [index * count // 2048 for index in selected_indices] == list(range(count))
    assert reply["scan_points"] != ref._display.preview(96)[:count]
    assert {key: reply[key] for key in safety} == safety
    assert bridge._scan is scan and len(outputs[-1][2]) == 2048
    print(
        f"T6 near-budget before={before} body={len(packet) - 4} packet={len(packet)} "
        f"fullQ=2048 preview={count}"
    )


def test_legal_ros_u64_only_disqualifies_display_not_full_q():
    from types import SimpleNamespace

    from senior_mapping.navigation_bridge import NativeNavigationBridge
    from test_shared_scan import decode, message, reference

    ref = reference()
    bridge = NativeNavigationBridge(SimpleNamespace(), ref, None)
    bridge.boot = "backend"
    outputs = []
    bridge._publish_transform = lambda stamp: None
    bridge._publish_current = lambda *args: outputs.append(args)
    msg = message()
    msg.scan.capture.sequence = 2**53
    scan = decode(msg)
    bridge.observe_scan(scan, msg.scan.capture)
    assert bridge._scan is scan and len(outputs[-1][2]) == 3
    assert ref.state("idle").scan_layer is None
    assert ref.display_reason == "display_integer_out_of_range"


async def test_collect_poll_deducts_original_q_deadline(rig):
    from types import SimpleNamespace

    from senior_contracts.wire import ScanLayerPayload, ScanPointPayload

    steady = [10.1]
    rig.agent._clock = SimpleNamespace(monotonic=lambda: steady[0])
    old = rig.state.collect

    async def collect():
        return replace(
            await old(),
            map_generation="R1",
            scan_points=(ScanPointPayload(x=1.0, y=2.0),),
            scan_layer=ScanLayerPayload(
                map_ref=dict(map_id=MAP.map_id, reference_revision=MAP.reference_revision),
                map_generation="R1",
                backend_boot="backend",
                source_id="a" * 64,
                sequence=1,
                sampled_at=10.0,
                expires_at=10.5,
                remaining_s=0.5,
                hit_count=1,
                preview_count=1,
                display_mode="preview",
                valid=True,
            ),
        )

    rig.state.collect = collect
    first = await rig.agent._collect()
    steady[0] = 10.4
    second = await rig.agent._collect()
    assert second.scan_layer.sampled_at == first.scan_layer.sampled_at == 10.0
    assert second.scan_layer.expires_at == first.scan_layer.expires_at == 10.5
    assert second.scan_layer.remaining_s == pytest.approx(0.1)
    steady[0] = 10.5
    expired = await rig.agent._collect()
    assert not expired.scan_layer.valid and expired.scan_points == ()


def test_scan_change_key_includes_tail_and_complete_observation_identity():
    from senior_contracts.wire import ScanLayerPayload, ScanPointPayload
    from vehicle_manager.agent.main import _snapshot_change_key

    layer = ScanLayerPayload(
        map_ref=dict(map_id=MAP.map_id, reference_revision=MAP.reference_revision),
        map_generation="R1",
        backend_boot="backend",
        source_id="a" * 64,
        sequence=1,
        sampled_at=10.0,
        expires_at=10.5,
        remaining_s=0.5,
        hit_count=2048,
        preview_count=96,
        display_mode="preview",
        valid=True,
    )
    base = RobotSnapshot(
        ROBOT,
        True,
        True,
        MAP,
        None,
        0,
        "idle",
        1.0,
        map_generation="R1",
        scan_layer=layer,
        scan_points=(ScanPointPayload(x=1.0, y=2.0),) * 96,
    )
    for patch in (
        {"sequence": 2},
        {"expires_at": 10.4},
        {"source_id": "b" * 64},
        {"backend_boot": "new"},
        {"valid": False},
    ):
        assert _snapshot_change_key(base) != _snapshot_change_key(
            replace(base, scan_layer=layer.model_copy(update=patch))
        )
    assert _snapshot_change_key(base) != _snapshot_change_key(
        replace(base, scan_points=base.scan_points[:95] + (ScanPointPayload(x=3.0, y=4.0),))
    )


def test_scan_layer_strict_contract_keeps_safe_integer_boundary_and_original_times():
    from senior_contracts.wire import ScanLayerPayload

    base = dict(
        map_ref=dict(map_id="map", reference_revision=2**53 - 1),
        map_generation="R1",
        backend_boot="backend",
        source_id="a" * 64,
        sequence=2**53 - 1,
        sampled_at=10.0,
        expires_at=10.5,
        remaining_s=0.5,
        hit_count=2048,
        preview_count=96,
        display_mode="preview",
        valid=True,
    )
    decoded = ScanLayerPayload.model_validate(base)
    assert decoded.sequence == 2**53 - 1 and decoded.sampled_at == 10.0
    with pytest.raises(ValidationError):
        ScanLayerPayload.model_validate({**base, "sequence": 2**53})
    with pytest.raises(ValidationError):
        ScanLayerPayload.model_validate(
            {**base, "map_ref": dict(map_id="map", reference_revision=2**53)}
        )


async def test_snapshot_collect_order_precedes_completion_and_delayed_send(snapshot_polls):
    runtime = snapshot_polls
    runtime.state.hold = asyncio.Event()
    release = runtime.state.hold
    await runtime.resume()
    await asyncio.wait_for(runtime.state.entered.wait(), 1)
    calls = runtime.state.calls
    runtime.state.generation = "R2"
    newer = asyncio.create_task(runtime.agent.publish_snapshot(ROBOT))
    runtime.tasks.append(newer)
    # Let the public entry reach the same collection gate as the periodic entry.
    for _ in range(5):
        await asyncio.sleep(0)
    assert runtime.state.calls == calls
    release.set()
    fresh = await asyncio.wait_for(newer, 1)
    assert fresh.map_generation == "R2"
    assert fresh.publication_sequence > runtime.link.snapshots[-2].publication_sequence > 0


async def test_new_link_collect_does_not_wait_for_retired_link_context(snapshot_polls):
    runtime = snapshot_polls
    runtime.state.hold = asyncio.Event()
    release = runtime.state.hold
    old = asyncio.create_task(runtime.agent.publish_snapshot(ROBOT))
    runtime.tasks.append(old)
    await asyncio.wait_for(runtime.state.entered.wait(), 1)
    replacement = runtime.new_link(2)
    runtime.agent._link, runtime.agent._epoch = replacement, replacement.epoch
    runtime.state.generation = "R2"
    fresh = await asyncio.wait_for(runtime.agent.publish_snapshot(ROBOT), 1)
    assert fresh.publication_sequence == 1 and fresh.map_generation == "R2"
    release.set()
    await old
    assert replacement.snapshots == [fresh]


async def test_delayed_snapshot_send_keeps_original_collect_ordinal(rig):
    from cloud.limits import CloudLimits
    from cloud.runtime_relay import Hub
    from heartbeat_test_support import RelaySocket
    from vehicle_manager.agent.production_bindings import WebSocketLink

    hub = Hub(CloudLimits())
    socket = RelaySocket(hub, ROBOT)
    entered, release = asyncio.Event(), asyncio.Event()

    class DelayedLink(WebSocketLink):
        async def send_snapshot(self, snapshot):
            if snapshot.publication_sequence == 1:
                entered.set()
                await release.wait()
            await super().send_snapshot(snapshot)

    link = DelayedLink(socket, ROBOT, socket.connection.epoch)
    rig.agent._link, rig.agent._epoch = link, link.epoch
    old = asyncio.create_task(rig.agent.publish_snapshot(ROBOT))
    try:
        await asyncio.wait_for(entered.wait(), 1)
        fresh = await asyncio.wait_for(rig.agent.publish_snapshot(ROBOT), 1)
        assert fresh.publication_sequence == 2
        assert hub.snapshots.get(ROBOT).sequence == 2
        release.set()
        previous = await asyncio.wait_for(old, 1)
        assert previous.publication_sequence == 1
        frames = [frame for frame in socket.sent if frame["type"] == "snapshot"]
        assert [frame["seq"] for frame in frames] == [2, 1]
        assert hub.snapshots.get(ROBOT).sequence == 2
    finally:
        release.set()
        await asyncio.gather(old, return_exceptions=True)
        rig.agent._link = None
        await link.close()


async def test_snapshot_sequence_exhaustion_closes_real_link_and_supervisor_reconnects(rig):
    from cloud.limits import CloudLimits
    from cloud.runtime_relay import Hub
    from heartbeat_test_support import RelaySocket
    from vehicle_manager.agent.production_bindings import WebSocketLink

    hub = Hub(CloudLimits())
    first_socket = RelaySocket(hub, ROBOT)
    first = WebSocketLink(first_socket, ROBOT, first_socket.connection.epoch)
    second_socket = None
    task = await start(rig, first)
    try:
        await until(lambda: hub.snapshots.get(ROBOT) is not None)
        context = rig.agent._snapshot_collection
        assert context.link is first
        context.sequence = 2**53 - 2
        last = await rig.agent.publish_snapshot(ROBOT)
        assert last.publication_sequence == 2**53 - 1
        assert hub.snapshots.get(ROBOT).sequence == 2**53 - 1
        # Supply the next connector result after exhaustion closes the current socket.
        with pytest.raises(ConnectionError, match="sequence"):
            await rig.agent.publish_snapshot(ROBOT)
        assert first_socket.closed
        second_socket = RelaySocket(hub, ROBOT)
        second = WebSocketLink(second_socket, ROBOT, second_socket.connection.epoch)
        rig.connector.add(second)
        await until(lambda: rig.agent._link is second and hub.snapshots.get(ROBOT).sequence > 0)
        assert second.epoch > first.epoch
        assert rig.agent._snapshot_collection.sequence < 2**53 - 1
        assert hub.snapshots.get(ROBOT).sequence == 1
    finally:
        await finish(task, rig)
