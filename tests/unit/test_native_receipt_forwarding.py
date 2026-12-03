"""Internal socket-to-callback flow over a real socketpair with a simulated ROS peer."""

import socket
import struct
import sys
import threading
import time
from types import ModuleType, SimpleNamespace

import pytest
from senior_sensor_ingress import native_receipt as receipt


@pytest.fixture
def channel(monkeypatch):
    clock = ModuleType("rclpy.clock")
    clock.Clock = lambda **_: object()
    clock.ClockType = SimpleNamespace(STEADY_TIME=object())
    serialization = ModuleType("rclpy.serialization")
    serialization.deserialize_message = lambda payload, _: payload.decode("ascii")
    monkeypatch.setitem(sys.modules, "rclpy", ModuleType("rclpy"))
    monkeypatch.setitem(sys.modules, clock.__name__, clock)
    monkeypatch.setitem(sys.modules, serialization.__name__, serialization)
    diagnostics = SimpleNamespace(
        pump=lambda _: None, duration=lambda *_: None, queue=lambda *_, **__: None
    )
    monkeypatch.setattr(receipt, "process_diagnostics", lambda: diagnostics)
    monkeypatch.delenv("SENIOR_RECOVERY_INPUT_CHILD", raising=False)
    delivered = []
    invalidations = []
    logger = SimpleNamespace(error=lambda *_: None, warning=lambda *_: None)
    node = SimpleNamespace(
        get_logger=lambda: logger,
        get_name=lambda: "unit_receipt",
        create_timer=lambda *_, **__: None,
        context=SimpleNamespace(on_shutdown=lambda _: None),
        resolve_topic_name=lambda topic: topic,
    )
    group = receipt.NativeReceiptGroup(node)
    group.add(
        str,
        "/unit/input",
        "configured_writer",
        "/",
        "sensor",
        lambda message, info: delivered.append((message, info)),
        lambda: invalidations.append(True),
    )
    group._started_at = time.monotonic()
    group._boot_id = "unit-native-boot"
    group._process = SimpleNamespace(
        poll=lambda: 0 if group._closed or group._attempt_stopping else None
    )
    receiver, writer = socket.socketpair()
    receiver.settimeout(0.1)  # Match the production channel so close can join its reader.
    group._socket = receiver
    group._thread = threading.Thread(target=group._receive)
    group._thread.start()

    def send(payload, generation, sequence, *, received=None):
        body = payload.encode("ascii")
        if received is None:
            received = time.monotonic_ns() - 5_000_000_000
        header = receipt._HEADER.pack(
            b"SDR2",
            1,
            0,
            generation,
            sequence,
            received,
            0,
            0,
            bytes(24),
            0,
            0,
            0,
            0,
            0,
            0,
            len(body),
        )
        writer.sendall(header + body)

    def wait_for(predicate):
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            with group._lock:
                assert not group._failed, group._failure_reason
                if predicate():
                    return
            time.sleep(0.001)
        pytest.fail("native receipt reader did not reach the expected state")

    def pending(expected):
        wait_for(lambda: sum(map(len, group._pending.values())) >= expected)

    def drain(expected):
        pending(expected)
        group._drain()

    try:
        yield SimpleNamespace(
            group=group,
            writer=writer,
            delivered=delivered,
            invalidations=invalidations,
            send=send,
            wait_for=wait_for,
            pending=pending,
            drain=drain,
        )
    finally:
        group.close()
        writer.close()
        assert not group._thread.is_alive()


def test_transport_forwards_late_payloads_with_record_only_gid_and_sequence(channel):
    channel.send("first", 1, 10)
    channel.send("second", 1, 1)
    channel.drain(2)
    assert [message for message, _ in channel.delivered] == ["first", "second"]
    assert [info["receipt_sequence"] for _, info in channel.delivered] == [10, 1]
    assert all(info["publisher_gid"] == bytes(24) for _, info in channel.delivered)


def test_old_generation_is_skipped_without_failing_the_whole_channel(channel):
    channel.send("current", 2, 1)
    channel.send("old", 1, 100)
    channel.send("next", 2, 0)
    channel.drain(2)
    assert [message for message, _ in channel.delivered] == ["current", "next"]
    assert not channel.group._failed


@pytest.mark.parametrize("response", ["matching_ack", "new_sdr2_frame"])
def test_sdp1_on_receipt_socket_does_not_renew_sample_evidence(channel, response):
    group = channel.group
    wire = struct.Struct("!4sQ")
    received = time.monotonic_ns() - 5_000_000_000
    channel.send("old sample", 1, 1, received=received)
    channel.drain(1)
    assert [message for message, _ in channel.delivered] == ["old sample"]
    previous_receipt = group._last_receipt
    previous_progress = group._loop_sequence
    invalidations = len(channel.invalidations)

    channel.writer.settimeout(2)
    with channel.writer.makefile("rb") as peer:
        request = peer.read(wire.size)
        magic, token = wire.unpack(request)
    assert magic == b"SDP1" and token > 0

    channel.writer.sendall(wire.pack(b"SDP1", token - 1))
    # The following SDR2 frame is a read barrier, but its unchanged stamp
    # cannot advance liveness or cancel the pending probe.
    channel.send("same timestamp", 1, 2, received=received)
    channel.pending(1)
    assert group._probe_pending is not None and group._probe_pending[0] == token
    assert group._loop_sequence == previous_progress
    assert group._last_receipt == previous_receipt
    channel.drain(1)
    assert len(channel.invalidations) > invalidations

    if response == "matching_ack":
        channel.writer.sendall(request[:5])
        channel.writer.sendall(request[5:])
        channel.wait_for(lambda: group._probe_pending is None)
        group._drain()
        assert group._last_receipt == previous_receipt
        assert [message for message, _ in channel.delivered] == ["old sample", "same timestamp"]
    else:
        fresh = time.monotonic_ns()
        channel.send("fresh sample", 1, 3, received=fresh)
        channel.drain(1)
        assert group._probe_pending is None
        assert channel.delivered[-1][0] == "fresh sample"
        assert channel.delivered[-1][1]["native_received_steady"] == fresh / 1e9
    assert group._loop_sequence == previous_progress + 1
    assert not group._failed


def test_attempt_cleanup_is_not_permanent_close_and_revokes_pending(channel):
    group = channel.group
    channel.send("pending", 1, 1)
    channel.pending(1)
    assert hasattr(group, "_cleanup_attempt")
    group._cleanup_attempt()
    assert not group._closed
    assert not group._thread.is_alive()
    assert group._boot_id == ""
    assert group._pending == {}


def test_native_exit10_joins_old_attempt_before_permission_and_uses_new_boot(
    channel, monkeypatch, tmp_path
):
    import subprocess
    from concurrent.futures import Future

    from vehicle_core.module_recovery import AttemptPermit
    from vehicle_core.recovery_transport import ProviderReply

    group = channel.group
    old_boot, old_reader = group._boot_id, group._thread
    child = subprocess.Popen([sys.executable, "-c", "raise SystemExit(10)"])
    child.wait(timeout=2)
    group._process = child
    group._failed = True
    group._failure_reason = "native exit 10"

    class Provider:
        def failure(self, reason, *, cleanup_proven):
            assert child.returncode == 10 and cleanup_proven
            assert not old_reader.is_alive() and group._process is None and group._boot_id == ""
            return ProviderReply(ok=True)

        def submit(self, action):
            assert action == "attempt"
            future = Future()
            future.set_result(
                ProviderReply(
                    ok=True,
                    permit=AttemptPermit(
                        allowed=True, service_run_id="a" * 32, owner_epoch=2, state_revision=2
                    ),
                )
            )
            return future

        def close(self):
            pass

    group._recovery = Provider()
    assert group._recover()
    assert group._started_at is None and not group._failed and not group._pending
    helper = tmp_path / "native-helper"
    helper.write_text("#!/usr/bin/env python3\nimport time\ntime.sleep(60)\n")
    helper.chmod(0o700)
    monkeypatch.setattr(receipt, "native_executable", lambda: helper)
    group.node.get_parameter = lambda name: SimpleNamespace(value=False)
    group._start()
    assert group._boot_id and group._boot_id != old_boot
    assert group._thread is not old_reader and group._thread.is_alive()
    group.close()
    assert not group._thread.is_alive() and group._closed
