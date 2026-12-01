"""Internal socket-to-callback flow; ROS deserialization alone is substituted."""

import socket
import sys
import threading
import time
from types import ModuleType, SimpleNamespace

import pytest
from senior_sensor_ingress import native_receipt as receipt


@pytest.fixture
def channel(monkeypatch):
    serialization = ModuleType("rclpy.serialization")
    serialization.deserialize_message = lambda payload, _: payload.decode("ascii")
    monkeypatch.setitem(sys.modules, "rclpy", ModuleType("rclpy"))
    monkeypatch.setitem(sys.modules, serialization.__name__, serialization)
    diagnostics = SimpleNamespace(pump=lambda _: None, duration=lambda *_: None)
    monkeypatch.setattr(receipt, "process_diagnostics", lambda: diagnostics)
    delivered = []
    group = receipt.NativeReceiptGroup.__new__(receipt.NativeReceiptGroup)
    logger = SimpleNamespace(error=lambda *_: None, warning=lambda *_: None)
    group.node = SimpleNamespace(get_logger=lambda: logger)
    group.inputs = [
        receipt._Input(
            str,
            "/unit/input",
            "configured_writer",
            "/",
            "sensor",
            lambda message, info: delivered.append((message, info)),
            lambda: None,
        )
    ]
    group._lock = threading.Lock()
    group._pending = {}
    group._queued_bytes = 0
    group._invalid = set()
    group._last_receipt = float("-inf")
    group._started_at = time.monotonic()
    group._boot_id = "unit-native-boot"
    group._failed = False
    group._failure_reason = ""
    group._closed = False
    group._attempt_stopping = False
    group._late_warning_at = float("-inf")
    group._process = None
    receiver, writer = socket.socketpair()
    receiver.settimeout(0.1)  # Match the production channel so close can join its reader.
    group._socket = receiver
    group._thread = threading.Thread(target=group._receive)
    group._thread.start()

    def send(payload, generation, sequence):
        body = payload.encode("ascii")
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

    def drain(expected):
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            with group._lock:
                ready = sum(map(len, group._pending.values())) >= expected or group._failed
            if ready:
                break
            time.sleep(0.001)
        assert not group._failed, group._failure_reason
        group._drain()

    try:
        yield SimpleNamespace(group=group, delivered=delivered, send=send, drain=drain)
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


def test_attempt_cleanup_is_not_permanent_close_and_revokes_pending(channel):
    group = channel.group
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
