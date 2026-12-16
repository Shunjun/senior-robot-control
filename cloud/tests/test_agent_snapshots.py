"""Task 14 fix: the relay accepts the agent's snapshot uplink and keeps it as a cache."""

from __future__ import annotations

import json
import time
from typing import Any

import pytest
from agent_fakes import MAP, ROBOT, simple
from cloud.limits import CloudLimits
from cloud.relay import CLOSE_BAD_FRAME, CLOSE_POLICY, Connection
from cloud.runtime_relay import Hub
from cloud.snapshots import SnapshotCache
from senior_contracts.snapshot import ChassisLinkStatus
from senior_contracts.wire import (
    ScanPointPayload,
    SnapshotEnvelope,
    serialize_envelope,
    validate_frame,
)
from vehicle_manager.agent.snapshots import HomeSummary, RobotSnapshot, snapshot_envelope

SNAPSHOT = RobotSnapshot(
    robot_id=ROBOT,
    connected=True,
    localized=True,
    map_ref=MAP,
    home=HomeSummary("home", MAP, "ready"),
    task_revision=6,
    runnable_task_ids=("patrol",),
    execution_status="idle",
    collected_at=1234.5,
)


class Rig:
    def __init__(self) -> None:
        self.now = [5000.0]
        self.sequence = 0
        self.hub = Hub(
            CloudLimits(), snapshots=SnapshotCache(stale_after=5.0, clock=lambda: self.now[0])
        )
        self.agent: Connection = self.hub.attach_agent(ROBOT)

    def frame(
        self,
        snapshot: RobotSnapshot = SNAPSHOT,
        *,
        epoch: int | None = None,
        robot_id: str = ROBOT,
        sequence: int | None = None,
    ) -> bytes:
        self.sequence += 1
        envelope = snapshot_envelope(
            snapshot,
            robot_id=robot_id,
            session_id="agent-session",
            connection_epoch=self.agent.epoch if epoch is None else epoch,
            request_id="snap-1",
            seq=self.sequence if sequence is None else sequence,
            expires_at=9e9,
        )
        return serialize_envelope(envelope)


async def test_raster_reads_receive_only_relay_owned_controller_scope() -> None:
    rig = Rig()
    first = rig.hub.attach_controller(ROBOT, "first")
    second = rig.hub.attach_controller(ROBOT, "second")
    assert first is not None and second is not None
    epoch = rig.agent.epoch
    frame = dict(
        v=1,
        type="map.manifest",
        robot_id=ROBOT,
        session_id="web",
        request_id="read-1",
        connection_epoch=epoch,
        seq=1,
        expires_at=time.time() + 10,
        payload={"map_ref": {"map_id": "map", "reference_revision": 1}},
    )

    def reject_pending() -> None:
        response = dict(
            frame,
            type="response",
            payload={
                "request_type": "map.manifest",
                "ok": False,
                "error": "conflict",
            },
        )
        rig.hub.handle_agent_frame(rig.agent, json.dumps(response).encode())

    legacy = json.dumps(frame).encode()
    rig.hub.handle_control_frame(first, legacy)
    assert await rig.agent.outbox.get() == legacy
    reject_pending()

    frame["payload"]["raster_read"] = {}
    rig.hub.handle_control_frame(first, json.dumps(frame).encode())
    forwarded = json.loads(await rig.agent.outbox.get())
    claims = forwarded["raster_owner"]
    assert claims["controller_generation"] == first.controller_generation
    assert claims["active_controllers"] == [
        first.controller_generation,
        second.controller_generation,
    ]
    assert claims["epoch"] == epoch
    reject_pending()

    spoof = dict(frame, raster_owner=claims)
    rig.hub.handle_control_frame(second, json.dumps(spoof).encode())
    assert second.outbox.closed and rig.agent.outbox.pending == 0
    rig.hub.detach(second)
    rig.hub.handle_control_frame(first, json.dumps(frame).encode())
    forwarded = json.loads(await rig.agent.outbox.get())
    assert forwarded["raster_owner"]["active_controllers"] == [first.controller_generation]
    assert forwarded["raster_owner"]["sequence"] > claims["sequence"]


async def test_binary_raster_routes_only_to_requester_and_rejects_truncation() -> None:
    import asyncio

    from senior_contracts.raster_binary import decode_batch, encode_batch
    from senior_contracts.responses import TypedResponseEnvelope
    from senior_contracts.wire import MAX_MESSAGE_BYTES

    rig = Rig()
    owner = rig.hub.attach_controller(ROBOT, "first")
    other = rig.hub.attach_controller(ROBOT, "second")
    assert owner and other
    for client in (owner, other):
        assert (
            json.loads(await asyncio.wait_for(client.outbox.get(), 1))["type"]
            == "control.connection"
        )
    ref = {"map_id": "map", "reference_revision": 1}
    frame = dict(
        v=1,
        type="map.manifest",
        robot_id=ROBOT,
        session_id="web",
        request_id="cut",
        connection_epoch=rig.agent.epoch,
        seq=1,
        expires_at=time.time() + 10,
        payload={"map_ref": ref, "raster_read": {}},
    )
    rig.hub.handle_control_frame(owner, json.dumps(frame).encode())
    await asyncio.wait_for(rig.agent.outbox.get(), 1)
    data = dict(
        robot_id=ROBOT,
        map_ref=ref,
        grid_id="grid",
        resolution=0.03,
        width=320,
        height=320,
        tile_size=32,
        origin=dict(x=0, y=0, yaw=0),
        raster_version=2,
        raster_batch=dict(read_id="read", offset=0, base_grid_id=None, map_generation="map:1"),
    )
    frame.update(type="response", payload=dict(request_type="map.manifest", ok=True, data=data))
    response = TypedResponseEnvelope.model_validate(frame)
    packet = encode_batch(response, (bytes(1024),) * 100, list(range(100)))
    assert len(packet) <= MAX_MESSAGE_BYTES and 0 < int.from_bytes(packet[8:12], "big") < 100
    with pytest.raises(ValueError):
        decode_batch(packet[:-1], ROBOT)
    rig.hub.handle_agent_frame(rig.agent, packet)
    assert await asyncio.wait_for(owner.outbox.get(), 1) == packet
    assert other.outbox.pending == 0


async def test_snapshot_frame_is_cached_with_last_synced_at() -> None:
    from dataclasses import replace

    from senior_contracts.snapshot import ModuleFault
    from vehicle_manager.agent.snapshot_bindings import vehicle_frame

    ui = vehicle_frame(
        None,
        sequence=1,
        connected=True,
        task=None,
        manual=None,
        manual_enabled=False,
        tasks_enabled=False,
        runtime_enabled=False,
        safety_revisions=(0, 0),
        now=1.0,
    )
    # The real lifecycle ingress permits diagnostic JSON extensions.
    ui.module_faults = {
        "mapping": ModuleFault.model_validate_json(
            b'{"module":"mapping","phase":"failed","detail":"fixture","vendor_diagnostic":{"counter":3}}'
        )
    }
    snapshot = replace(SNAPSHOT, vehicle_ui=ui)
    rig = Rig()
    rig.hub.handle_agent_frame(rig.agent, rig.frame(snapshot))
    assert not rig.agent.outbox.closed
    cached = rig.hub.snapshots.get(ROBOT)
    assert cached is not None
    assert cached.snapshot == validate_frame(rig.frame(snapshot), ROBOT).payload
    assert cached.last_synced_at == 5000.0 and cached.stale is False
    controller = _controller(rig)
    public = _pushed(controller)[-1]["payload"]["vehicle_ui"]
    assert public["module_faults"]["mapping"]["vendor_diagnostic"] == {"counter": 3}
    assert public["schema"] == 1


def test_agent_snapshot_preserves_legacy_task_summary_without_name() -> None:
    from dataclasses import replace

    from vehicle_manager.agent.snapshots import TaskSummary

    snapshot = replace(
        SNAPSHOT,
        tasks=(TaskSummary("legacy", 0, True), TaskSummary("named", 1, True, "Patrol")),
    )
    rig = Rig()
    raw = rig.frame(snapshot)
    expected = [
        {"task_id": "legacy", "revision": 0, "enabled": True},
        {"task_id": "named", "revision": 1, "enabled": True, "name": "Patrol"},
    ]
    assert json.loads(raw)["payload"]["tasks"] == expected
    rig.hub.handle_agent_frame(rig.agent, raw)
    assert not rig.agent.outbox.closed
    cached = rig.hub.snapshots.get(ROBOT)
    assert cached is not None
    assert cached.snapshot.tasks[0].name is None
    assert "name" not in cached.snapshot.tasks[0].model_fields_set
    assert _pushed(_controller(rig))[-1]["payload"]["tasks"] == expected

    with pytest.raises(ValueError):
        rig.frame(replace(SNAPSHOT, tasks=(TaskSummary("invalid", 0, True, "   "),)))


async def test_snapshot_goes_stale_when_the_robot_goes_offline() -> None:
    rig = Rig()
    rig.hub.handle_agent_frame(rig.agent, rig.frame())
    rig.now[0] = 5001.0
    rig.hub.detach(rig.agent)
    cached = rig.hub.snapshots.get(ROBOT)
    assert cached is not None and cached.stale is True
    assert cached.last_synced_at == 5000.0 and cached.snapshot.task_revision == 6
    assert cached.snapshot.connected is False


async def test_superseded_socket_does_not_mark_the_new_one_offline() -> None:
    rig = Rig()
    newer = rig.hub.attach_agent(ROBOT)
    rig.hub.handle_agent_frame(newer, rig.frame(epoch=newer.epoch))
    rig.hub.detach(rig.agent)
    cached = rig.hub.snapshots.get(ROBOT)
    assert cached is not None and cached.stale is False


async def test_snapshot_from_an_older_epoch_is_dropped() -> None:
    rig = Rig()
    newer = rig.hub.attach_agent(ROBOT)
    rig.hub.handle_agent_frame(newer, rig.frame(epoch=rig.agent.epoch))
    assert rig.hub.snapshots.get(ROBOT) is None
    assert not newer.outbox.closed


async def test_snapshot_for_another_robot_closes_the_socket() -> None:
    rig = Rig()
    rig.hub.handle_agent_frame(rig.agent, rig.frame(robot_id="robot-2"))
    assert await rig.agent.outbox.get() == CLOSE_BAD_FRAME
    assert rig.hub.snapshots.get("robot-2") is None


async def test_command_frame_on_the_agent_socket_is_still_rejected() -> None:
    rig = Rig()
    rig.hub.handle_agent_frame(rig.agent, serialize_envelope(simple("drive.stop", seq=1)))
    assert await rig.agent.outbox.get() == CLOSE_POLICY
    assert rig.hub.snapshots.get(ROBOT) is None


async def test_a_controller_cannot_inject_a_snapshot() -> None:
    rig = Rig()
    controller = rig.hub.attach_controller(ROBOT, "session-hash")
    assert controller is not None
    rig.hub.handle_control_frame(controller, rig.frame())
    assert await controller.outbox.get() == CLOSE_POLICY
    assert rig.hub.snapshots.get(ROBOT) is None


def test_cache_requires_positive_staleness() -> None:
    with pytest.raises(ValueError):
        SnapshotCache(stale_after=0)


# --------------------------------------------------------------- push to the browser


def _pushed(controller: Connection) -> list[dict[str, Any]]:
    frames: list[dict[str, Any]] = []
    while controller.outbox.pending:
        item = controller.outbox._items.popleft()  # noqa: SLF001
        frame = json.loads(item[1])
        if frame["type"] == "control.connection":
            assert frame["v"] == 1 and frame["robot_id"] == controller.robot_id
        else:
            frames.append(frame)
    return frames


def _controller(rig: Rig, robot_id: str = ROBOT) -> Connection:
    controller = rig.hub.attach_controller(robot_id, "session-hash")
    assert controller is not None
    return controller


async def test_agent_relays_independent_unlocalized_samples_without_renewing_deadlines(tmp_path):
    from dataclasses import replace
    from types import SimpleNamespace

    from agent_fakes import FakeState
    from senior_contracts.snapshot import LocalLidar, LocalObservations, LocalOdometry
    from test_agent import idle_agent
    from vehicle_manager.agent.production_bindings import WebSocketLink

    rig = Rig()
    now = [25.0]
    rig.hub.snapshots = SnapshotCache(clock=lambda: rig.now[0], monotonic=lambda: now[0])
    rig.hub.snapshots.begin_session(ROBOT, rig.agent.epoch)
    controller = _controller(rig)
    fields = dict(sequence=1, stamp_ns="100000000000", sampled_at=100.0, expires_at=101.0)
    wheel = LocalOdometry(
        **fields,
        frame="odom_combined",
        child_frame="base_footprint",
        source_id="a" * 64,
        remaining_s=0.4,
        pose={"x": 1.0, "y": 0.0, "yaw": 0.0},
    )
    scan = LocalLidar(
        **fields,
        frame="laser",
        source_id="b" * 64,
        remaining_s=0.8,
        points=[0.0, 2.0],
    )

    class State(FakeState):
        observations = LocalObservations(odometry=wheel, lidar=scan)

        async def collect(self):
            return replace(
                await super().collect(),
                localized=False,
                map_ref=None,
                local_observations=self.observations,
            )

    class Socket:
        async def send(self, data):
            rig.hub.handle_agent_frame(rig.agent, data.encode())

        async def close(self):
            pass

    state = State()
    link = WebSocketLink(Socket(), ROBOT, rig.agent.epoch)
    agent = await idle_agent(tmp_path, link, state, clock=SimpleNamespace(monotonic=lambda: 100.0))
    agent._link, agent._epoch = link, link.epoch
    try:
        await agent.publish_snapshot(ROBOT)
        first = _pushed(controller)[-1]
        assert first["seq"] > 0
        payload = first["payload"]
        assert payload["map_ref"] is None and not payload["localized"]
        assert payload["local_observations"]["odometry"]["frame"] == "odom_combined"
        assert payload["local_observations"]["lidar"]["frame"] == "laser"

        now[0] += 0.5
        await agent.publish_snapshot(ROBOT)
        second = _pushed(controller)[-1]
        assert second["seq"] > first["seq"]
        assert set(second["payload"]["local_observations"]) == {"lidar"}
        assert second["payload"]["local_observations"]["lidar"]["remaining_s"] == pytest.approx(0.3)

        state.observations = LocalObservations(odometry=wheel)
        await agent.publish_snapshot(ROBOT)
        assert "local_observations" not in _pushed(controller)[-1]["payload"]
        state.observations = LocalObservations(lidar=scan)
        await agent.publish_snapshot(ROBOT)
        assert "local_observations" not in _pushed(controller)[-1]["payload"]

        rig.hub.attach_agent(ROBOT)
        assert "local_observations" not in _pushed(controller)[-1]["payload"]
        assert rig.hub.snapshots.get(ROBOT).snapshot.local_observations is None
    finally:
        await agent._release()


async def test_a_new_controller_receives_the_cached_snapshot() -> None:
    rig = Rig()
    rig.hub.handle_agent_frame(rig.agent, rig.frame())
    rig.now[0] = 5002.0
    controller = _controller(rig)
    (frame,) = _pushed(controller)
    assert frame["type"] == "snapshot" and frame["robot_id"] == ROBOT
    assert frame["connection_epoch"] == rig.agent.epoch
    assert frame["payload"]["task_revision"] == 6
    assert frame["payload"]["stale"] is False
    assert frame["payload"]["last_synced_at"] == 5000.0
    assert frame["payload"]["connected"] is True
    assert "chassis_link" not in frame["payload"]
    assert "chassis_paused" not in frame["payload"]


async def test_chassis_pause_and_readiness_survive_snapshot_relay() -> None:
    rig = Rig()
    controller = _controller(rig)
    states: tuple[tuple[ChassisLinkStatus, bool, str | None], ...] = (
        ("disconnected", False, "chassis_serial_disconnected"),
        ("connected", False, "localization_matching"),
        ("connected", True, None),
    )
    for link, ready, reason in states:
        uplink = validate_frame(rig.frame(), ROBOT)
        assert isinstance(uplink, SnapshotEnvelope)
        uplink.payload.chassis_link = link
        uplink.payload.chassis_paused = True
        uplink.payload.navigation_ready = ready
        uplink.payload.navigation_block_reason = reason
        uplink.payload.execution_status = "paused"
        rig.hub.handle_agent_frame(rig.agent, serialize_envelope(uplink))
        (public,) = _pushed(controller)
        payload = public["payload"]
        assert payload["chassis_link"] == link
        assert payload["chassis_paused"] is True
        assert payload["navigation_ready"] is ready
        assert payload.get("navigation_block_reason") == reason
        assert payload["execution_status"] == "paused"


async def test_a_controller_with_no_cache_is_sent_nothing() -> None:
    rig = Rig()
    assert _pushed(_controller(rig)) == []


async def test_a_stale_cache_reaches_a_new_controller_as_stale_with_its_own_sync_time() -> None:
    rig = Rig()
    rig.hub.handle_agent_frame(rig.agent, rig.frame())
    rig.now[0] = 5100.0
    (frame,) = _pushed(_controller(rig))
    assert frame["payload"]["stale"] is True
    assert frame["payload"]["last_synced_at"] == 5000.0
    assert frame["payload"]["connected"] is False


async def test_a_cache_change_is_pushed_to_that_robots_controllers_only() -> None:
    rig = Rig()
    mine = _controller(rig)
    mine_too = _controller(rig)
    other = _controller(rig, "robot-2")
    rig.hub.handle_agent_frame(rig.agent, rig.frame())
    for controller in (mine, mine_too):
        (frame,) = _pushed(controller)
        assert frame["payload"]["stale"] is False
        assert frame["payload"]["last_synced_at"] == 5000.0
        assert frame["connection_epoch"] == rig.agent.epoch
    assert _pushed(other) == []


async def test_losing_the_agent_pushes_a_stale_frame_without_an_epoch() -> None:
    rig = Rig()
    controller = _controller(rig)
    rig.hub.handle_agent_frame(rig.agent, rig.frame())
    _pushed(controller)
    rig.now[0] = 5001.0
    rig.hub.detach(rig.agent)
    (frame,) = _pushed(controller)
    assert frame["payload"]["stale"] is True
    assert frame["payload"]["connected"] is False
    assert frame["payload"]["last_synced_at"] == 5000.0
    assert frame["connection_epoch"] == 0


async def test_a_new_agent_epoch_reaches_the_controllers_with_the_cache() -> None:
    rig = Rig()
    rig.hub.handle_agent_frame(rig.agent, rig.frame())
    controller = _controller(rig)
    _pushed(controller)
    newer = rig.hub.attach_agent(ROBOT)
    (frame,) = _pushed(controller)
    assert frame["connection_epoch"] == newer.epoch == rig.agent.epoch + 1


async def test_queued_snapshots_coalesce_to_the_newest() -> None:
    rig = Rig()
    controller = _controller(rig)
    rig.hub.handle_agent_frame(rig.agent, rig.frame())
    rig.now[0] = 5001.0
    rig.hub.handle_agent_frame(rig.agent, rig.frame())
    (frame,) = _pushed(controller)
    assert frame["payload"]["last_synced_at"] == 5001.0


def test_an_agent_uplink_may_omit_the_cache_fields() -> None:
    body = json.loads(Rig().frame())
    body["payload"].pop("stale", None)
    body["payload"].pop("last_synced_at", None)
    envelope = validate_frame(json.dumps(body).encode(), ROBOT)
    assert isinstance(envelope, SnapshotEnvelope)
    assert envelope.payload.stale is False and envelope.payload.last_synced_at is None


def scan_snapshot(*, source="a", sequence=1, generation="R1", remaining=0.2, valid=True):
    from dataclasses import replace

    from senior_contracts.wire import MapRefPayload, ScanLayerPayload

    return replace(
        SNAPSHOT,
        map_generation=generation,
        scan_layer=ScanLayerPayload(
            map_ref=MapRefPayload(map_id=MAP.map_id, reference_revision=MAP.reference_revision),
            map_generation=generation,
            backend_boot="backend",
            source_id=source * 64,
            sequence=sequence,
            sampled_at=10.0,
            expires_at=10.5,
            remaining_s=remaining,
            hit_count=1,
            preview_count=1 if valid else 0,
            display_mode="preview",
            valid=valid,
        ),
        scan_points=(1.0, 2.0) if valid else (),
    )


def test_flat_scan_relay_counts_pairs_and_preserves_coordinates():
    from dataclasses import replace

    rig = Rig()
    frame = rig.frame(replace(scan_snapshot(), scan_points=(1.25, -2.5)))
    received = validate_frame(frame, ROBOT)
    cached = rig.hub.snapshots.store(received).snapshot
    assert cached.scan_points == [1.25, -2.5]
    assert cached.scan_layer.preview_count == 1


def test_scan_cache_duplicate_and_new_controller_deduct_residence():
    rig = Rig()
    steady = [100.0]
    rig.hub.snapshots = SnapshotCache(clock=lambda: rig.now[0], monotonic=lambda: steady[0])
    rig.hub.handle_agent_frame(rig.agent, rig.frame(scan_snapshot()))
    steady[0] = 100.1
    rig.hub.handle_agent_frame(rig.agent, rig.frame(scan_snapshot(remaining=0.5)))
    assert rig.hub.snapshots.get(ROBOT).snapshot.scan_layer.remaining_s == pytest.approx(0.1)
    steady[0] = 100.21
    cached = rig.hub.snapshots.get(ROBOT)
    assert not cached.snapshot.scan_layer.valid and cached.snapshot.scan_points == []
    controller = rig.hub.attach_controller(ROBOT, "scan-cache")
    assert controller is not None
    (frame,) = _pushed(controller)
    assert frame["payload"]["scan_layer"]["valid"] is False
    assert frame["payload"].get("scan_points", []) == []
    # Same cache projection is used by newly attached controllers; no new lease.
    assert not rig.hub.snapshots.get(ROBOT).snapshot.scan_layer.valid


def scan_cache_store():
    rig = Rig()
    cache = SnapshotCache(monotonic=lambda: 100.0)

    def store(snapshot, *, sequence=None):
        return cache.store(validate_frame(rig.frame(snapshot, sequence=sequence), ROBOT)).snapshot

    return store


def test_scan_cache_rejects_low_sequence():
    store = scan_cache_store()
    assert store(scan_snapshot(sequence=2)).scan_layer.valid
    assert not store(scan_snapshot(sequence=1)).scan_layer.valid


def test_scan_cache_keeps_known_source_retired():
    store = scan_cache_store()
    old = scan_snapshot(sequence=10)
    assert store(old).scan_layer.valid
    assert store(scan_snapshot(source="b")).scan_layer.valid
    assert store(old, sequence=1).scan_layer.source_id == "b" * 64


def test_scan_cache_retires_reference_before_new_q_arrives():
    from dataclasses import replace

    store = scan_cache_store()
    assert store(scan_snapshot()).scan_layer.valid
    store(replace(scan_snapshot(generation="R2"), scan_layer=None, scan_points=()))
    assert store(scan_snapshot(sequence=3), sequence=1).scan_layer is None
    assert store(scan_snapshot(generation="R2")).scan_layer.valid
    assert store(scan_snapshot(generation="R1", sequence=4), sequence=1).map_generation == "R2"


def test_scan_cache_keeps_known_boot_retired():
    from dataclasses import replace

    store = scan_cache_store()
    original = scan_snapshot()
    assert store(original).scan_layer.valid
    newer = replace(
        original,
        scan_layer=original.scan_layer.model_copy(update=dict(backend_boot="new-boot", sequence=2)),
    )
    assert store(newer).scan_layer.valid
    assert store(original, sequence=1).scan_layer.backend_boot == "new-boot"


def test_retired_reference_without_layer_preserves_current_scan_deadline():
    from dataclasses import replace

    rig = Rig()
    steady = [100.0]
    cache = SnapshotCache(clock=lambda: rig.now[0], monotonic=lambda: steady[0])

    def store(snapshot, *, sequence=None):
        return cache.store(validate_frame(rig.frame(snapshot, sequence=sequence), ROBOT)).snapshot

    first = scan_snapshot(remaining=0.4)
    current = scan_snapshot(generation="R2", remaining=0.4)
    assert store(first).scan_layer.valid
    assert store(current).scan_layer.valid
    deadline = cache._scan_deadline[ROBOT]
    steady[0] = 100.05
    store(replace(first, scan_layer=None, scan_points=()), sequence=1)
    assert cache._scan_deadline[ROBOT] == deadline == 100.4
    repeated = store(current)
    assert repeated.scan_layer.valid and len(repeated.scan_points) == 2
    assert repeated.scan_layer.remaining_s == pytest.approx(0.35)
    assert cache._scan_deadline[ROBOT] == deadline
    steady[0] = deadline
    expired = cache.get(ROBOT).snapshot
    assert not expired.scan_layer.valid and expired.scan_points == []


def test_current_reference_without_layer_still_revokes_same_scan():
    from dataclasses import replace

    store = scan_cache_store()
    current = scan_snapshot()
    assert store(current).scan_layer.valid
    store(replace(current, scan_layer=None, scan_points=()))
    repeated = store(current)
    assert not repeated.scan_layer.valid and repeated.scan_points == []


def test_snapshot_publication_order_rejects_old_wire_and_legacy_after_ordered():
    rig = Rig()
    first = json.loads(rig.frame(scan_snapshot()))
    first["seq"] = 1
    second = json.loads(rig.frame(scan_snapshot(generation="R2")))
    second["seq"] = 2
    rig.hub.handle_agent_frame(rig.agent, json.dumps(first).encode())
    rig.hub.handle_agent_frame(rig.agent, json.dumps(second).encode())
    deadline = rig.hub.snapshots._scan_deadline[ROBOT]
    rig.hub.handle_agent_frame(rig.agent, json.dumps(first).encode())
    legacy = json.loads(rig.frame(SNAPSHOT))
    legacy["seq"] = 0
    rig.hub.handle_agent_frame(rig.agent, json.dumps(legacy).encode())
    cached = rig.hub.snapshots.get(ROBOT)
    assert cached.snapshot.map_generation == "R2"
    assert cached.sequence == 2
    assert rig.hub.snapshots._scan_deadline[ROBOT] == deadline
    controller = _controller(rig)
    assert _pushed(controller)[0]["seq"] == 2
    newer = rig.hub.attach_agent(ROBOT)
    assert newer.epoch == 2
    cached = rig.hub.snapshots.get(ROBOT)
    assert cached.sequence == 0
    assert not cached.snapshot.scan_layer.valid and cached.snapshot.scan_points == []


async def test_ordered_agent_long_session_keeps_one_scan_slot_and_rejects_original_wire(tmp_path):
    import hashlib
    import os
    from dataclasses import replace
    from pathlib import Path
    from types import SimpleNamespace

    from agent_fakes import FakeState
    from test_agent import idle_agent
    from vehicle_manager.agent.production_bindings import WebSocketLink

    rig = Rig()
    rig.hub.snapshots = SnapshotCache(clock=lambda: rig.now[0], monotonic=lambda: 100.0)
    controller = _controller(rig)
    downstream = []
    uplink = []

    class State(FakeState):
        index = 0

        async def collect(self):
            value = scan_snapshot(
                generation=f"R{self.index}",
                source="a",
                remaining=0.5,
            )
            layer = value.scan_layer.model_copy(
                update=dict(
                    backend_boot=f"boot{self.index}",
                    source_id=hashlib.sha256(str(self.index).encode()).hexdigest(),
                    sampled_at=100.0,
                    expires_at=100.5,
                )
            )
            return replace(
                await super().collect(),
                localized=True,
                map_ref=MAP,
                map_generation=value.map_generation,
                scan_layer=layer,
                scan_points=(ScanPointPayload(x=value.scan_points[0], y=value.scan_points[1]),),
            )

    class Socket:
        async def send(self, data):
            uplink.append(data)
            rig.hub.handle_agent_frame(rig.agent, data.encode())
            downstream.extend(_pushed(controller))

        async def close(self):
            pass

    state = State()
    link = WebSocketLink(Socket(), ROBOT, rig.agent.epoch)
    agent = await idle_agent(tmp_path, link, state, clock=SimpleNamespace(monotonic=lambda: 100.0))
    agent._link, agent._epoch = link, link.epoch
    checkpoints = []
    try:
        for index in range(1026):
            state.index = index
            published = await agent.publish_snapshot(ROBOT)
            assert published.publication_sequence == index + 1
            cached = rig.hub.snapshots.get(ROBOT)
            assert cached.snapshot.scan_layer.valid and len(cached.snapshot.scan_points) == 2
            assert cached.sequence == index + 1
            # Every robot-keyed table holds one current slot; no retired identity container.
            sizes = {
                name: len(value)
                for name, value in vars(rig.hub.snapshots).items()
                if isinstance(value, dict)
            }
            assert all(size == 1 for size in sizes.values())
            retired_entries = sum(
                len(value)
                for table in vars(rig.hub.snapshots).values()
                if isinstance(table, dict)
                for value in table.values()
                if isinstance(value, set)
            )
            assert retired_entries == 0
            if index in (1022, 1023, 1024, 1025):
                checkpoints.append(
                    dict(count=index + 1, tables=sizes, retired_entries=0, valid=True)
                )
        deadline = rig.hub.snapshots._scan_deadline[ROBOT]
        for old in (uplink[0], uplink[512], uplink[1023]):
            rig.hub.handle_agent_frame(rig.agent, old.encode())
            cached = rig.hub.snapshots.get(ROBOT)
            assert cached.sequence == 1026 and cached.snapshot.map_generation == "R1025"
            assert rig.hub.snapshots._scan_deadline[ROBOT] == deadline
        # Optional cross-language evidence consumed by the external real-client/hook probe.
        artifact = os.environ.get("T6_ORDER_ARTIFACT")
        if artifact:
            Path(artifact).write_text(
                json.dumps(
                    dict(
                        robot_id=ROBOT,
                        epoch=link.epoch,
                        frames=downstream,
                        checkpoints=checkpoints,
                        uplink_ordinals=[json.loads(raw)["seq"] for raw in uplink],
                    )
                )
            )
    finally:
        agent._link = None
        await link.close()
        await agent._cleanup()


def test_scan_publication_legacy_and_safe_integer_boundary():
    rig = Rig()
    rig.hub.handle_agent_frame(rig.agent, rig.frame(SNAPSHOT, sequence=0))
    assert rig.hub.snapshots.get(ROBOT).sequence == 0
    rig.hub.handle_agent_frame(rig.agent, rig.frame(scan_snapshot(), sequence=0))
    assert rig.hub.snapshots.get(ROBOT).snapshot.scan_layer is None
    rig.hub.handle_agent_frame(rig.agent, rig.frame(scan_snapshot(), sequence=2**53 - 1))
    assert rig.hub.snapshots.get(ROBOT).snapshot.scan_layer.valid
    rig.hub.handle_agent_frame(
        rig.agent, rig.frame(scan_snapshot(generation="unsafe"), sequence=2**53)
    )
    rig.hub.handle_agent_frame(rig.agent, rig.frame(SNAPSHOT, sequence=0))
    cached = rig.hub.snapshots.get(ROBOT)
    assert cached.sequence == 2**53 - 1 and cached.snapshot.map_generation == "R1"


def test_new_epoch_revokes_cached_q_and_same_q_before_new_scan_restores_display():
    rig = Rig()
    steady = [100.0]
    rig.hub.snapshots = SnapshotCache(clock=lambda: rig.now[0], monotonic=lambda: steady[0])
    current = scan_snapshot(remaining=0.4)
    rig.hub.handle_agent_frame(rig.agent, rig.frame(current))
    assert rig.hub.snapshots.get(ROBOT).snapshot.scan_layer.valid
    controller = _controller(rig)
    _pushed(controller)
    newer = rig.hub.attach_agent(ROBOT)
    (frame,) = _pushed(controller)
    assert frame["seq"] == 0 and frame["connection_epoch"] == newer.epoch
    assert not frame["payload"]["scan_layer"]["valid"]
    assert frame["payload"].get("scan_points", []) == []
    rig.hub.handle_agent_frame(newer, rig.frame(current, epoch=newer.epoch, sequence=1))
    assert not rig.hub.snapshots.get(ROBOT).snapshot.scan_layer.valid
    rig.hub.handle_agent_frame(
        newer, rig.frame(scan_snapshot(sequence=2), epoch=newer.epoch, sequence=2)
    )
    cached = rig.hub.snapshots.get(ROBOT)
    assert cached.sequence == 2 and cached.snapshot.scan_layer.valid
    second_controller = _controller(rig)
    assert _pushed(second_controller)[0]["seq"] == 2
    rig.hub.handle_agent_frame(rig.agent, rig.frame(current))
    rig.hub.handle_agent_frame(newer, rig.frame(current, epoch=rig.agent.epoch))
    assert rig.hub.snapshots.get(ROBOT).sequence == 2
