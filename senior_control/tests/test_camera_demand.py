"""Demand ownership uses real child processes; no ROS or motion command is started."""

import asyncio
import sys
import tempfile
import time
from pathlib import Path

import pytest
from vehicle_manager.media.camera_demand import CameraDemand


@pytest.fixture
def service_root():
    with tempfile.TemporaryDirectory(prefix="camera-", dir="/tmp") as directory:
        yield Path(directory).resolve()


async def wait_until(condition):
    for _ in range(200):
        if condition():
            return
        await asyncio.sleep(0.01)
    raise AssertionError("camera ownership did not converge")


async def test_camera_shared_until_last_consumer_releases():
    children = []

    async def start(component):
        child = await asyncio.create_subprocess_exec(
            sys.executable, "-c", "import time; time.sleep(60)"
        )
        children.append(child)
        return child

    async def stop(child):
        if child.returncode is None:
            child.terminate()
        await child.wait()

    owner = CameraDemand(start=start, stop=stop)
    task = asyncio.create_task(owner.run())
    try:
        await asyncio.sleep(0.03)
        assert not children
        assert owner.request("camera.acquire", "preview")["ok"]
        await wait_until(lambda: len(children) == 1)
        assert owner.request("camera.acquire", "depth-consumer")["ok"]
        owner.request("camera.release", "preview")
        await asyncio.sleep(0.03)
        assert children[0].returncode is None
        assert len(children) == 1
        owner.request("camera.release", "depth-consumer")
        await wait_until(lambda: children[0].returncode is not None)
    finally:
        await owner.close()
        await task


async def test_abandoned_camera_lease_expires():
    children = []

    async def start(component):
        child = await asyncio.create_subprocess_exec(
            sys.executable, "-c", "import time; time.sleep(60)"
        )
        children.append(child)
        return child

    async def stop(child):
        if child.returncode is None:
            child.terminate()
        await child.wait()

    owner = CameraDemand(start=start, stop=stop, lease_seconds=0.08)
    task = asyncio.create_task(owner.run())
    try:
        owner.request("camera.acquire", "lost-agent")
        await wait_until(lambda: len(children) == 1)
        await wait_until(lambda: children[0].returncode is not None)
        assert not owner.request("camera.renew", "lost-agent")["ok"]
    finally:
        await owner.close()
        await task


async def test_compression_consumer_does_not_restart_shared_capture():
    children = {}

    async def start(component):
        child = await asyncio.create_subprocess_exec(
            sys.executable, "-c", "import time; time.sleep(60)"
        )
        children[component] = child
        return child

    async def stop(child):
        if child.returncode is None:
            child.terminate()
        await child.wait()

    owner = CameraDemand(start=start, stop=stop)
    task = asyncio.create_task(owner.run())
    try:
        owner.request("camera.acquire", "preview", ["color"])
        await wait_until(lambda: "capture" in children)
        capture = children["capture"]
        owner.request("camera.acquire", "recorder", ["jpeg", "depth_compressed"])
        await wait_until(lambda: len(children) == 3)
        owner.request("camera.release", "preview")
        await asyncio.sleep(0.03)
        assert capture.returncode is None
        owner.request("camera.acquire", "depth-reader", ["depth"])
        owner.request("camera.release", "recorder")
        await wait_until(
            lambda: all(children[k].returncode is not None for k in ["jpeg", "depth_compressed"])
        )
        assert children["capture"] is capture
        assert capture.returncode is None
    finally:
        await owner.close()
        await task
    assert capture.returncode is not None


async def test_production_preview_releases_lease_source_and_encoder(service_root, monkeypatch):
    import threading

    import senior_sensor_ingress.ros_video as ros_video
    from vehicle_manager.agent.config import AgentConfig
    from vehicle_manager.agent.production import _media_binding
    from vehicle_manager.media.stream import SessionDescription, VideoSession

    from vehicle_core.ipc import IpcServer

    aiortc = pytest.importorskip("aiortc")
    sources = []
    children = []

    class Source:
        def __init__(self, *args, **kwargs):
            self.closed = False
            sources.append(self)

        async def next_frame(self, timeout):
            await asyncio.sleep(timeout)
            return None

        async def close(self):
            self.closed = True

    async def start(component):
        child = await asyncio.create_subprocess_exec(
            sys.executable, "-c", "import time; time.sleep(60)"
        )
        children.append(child)
        return child

    async def stop(child):
        if child.returncode is None:
            child.terminate()
        await child.wait()

    owner = CameraDemand(start=start, stop=stop)
    task = asyncio.create_task(owner.run())

    async def handle(request):
        return owner.request(request["type"], request.get("token"), request.get("capabilities"))

    server = IpcServer(service_root / "service.sock", handle)
    await server.start()
    monkeypatch.setattr(ros_video, "RosCameraSource", Source)
    binding = _media_binding(
        AgentConfig(
            robot_id="robot-a",
            cloud_url="wss://example.test",
            device_token="test-only",
            database_path=service_root / "agent.db",
            socket_path=service_root / "agent.sock",
            ros_video_topic="/camera/color/image_raw",
        )
    )
    before = set(threading.enumerate())
    client = aiortc.RTCPeerConnection()
    client.addTransceiver("video", direction="recvonly")
    try:
        session = binding.session()
        assert isinstance(session, VideoSession)
        await client.setLocalDescription(await client.createOffer())
        await session.offer("robot-a", SessionDescription("offer", client.localDescription.sdp))
        await wait_until(lambda: bool(children))
        workers = [t for t in threading.enumerate() if t not in before and t.name == "video-encode"]
        assert len(workers) == 1
        await session.close()
        await wait_until(lambda: children[0].returncode is not None)
        assert sources[0].closed
        assert not workers[0].is_alive()
    finally:
        await binding.close()
        await client.close()
        await server.close()
        await owner.close()
        await task


def test_compression_gate_limits_work_to_fifteen_fps_and_keeps_latest_payload():
    from senior_sensor_ingress.camera_rate_limit import LatestImageGate

    gate = LatestImageGate()
    emitted = []
    for index in range(30):
        gate.offer(f"original-serialized-header-and-pixels:{index}".encode())
        image = gate.take(index / 30)
        if image is not None:
            emitted.append((index / 30, image))
    assert 14 <= len(emitted) <= 15
    assert all(b[0] - a[0] >= 1 / 15 - 1e-9 for a, b in zip(emitted, emitted[1:], strict=False))
    gate.offer(b"superseded-frame")
    gate.offer(b"newest-original-header-and-pixels")
    assert gate.take(0.98) is None
    assert gate.take(1.04) == b"newest-original-header-and-pixels"
    assert gate.take(1.2) is None


def test_preview_without_optional_ros_package_is_disabled(monkeypatch, tmp_path):
    import builtins

    from vehicle_manager.agent import production
    from vehicle_manager.agent.config import AgentConfig

    original_import = builtins.__import__

    def without_ros_camera(name, *args, **kwargs):
        if name == "senior_sensor_ingress.ros_video":
            raise ModuleNotFoundError("optional ROS package absent", name="senior_sensor_ingress")
        return original_import(name, *args, **kwargs)

    monkeypatch.setattr(production, "find_spec", lambda name: object())
    monkeypatch.setattr(builtins, "__import__", without_ros_camera)
    binding = production._media_binding(
        AgentConfig(
            robot_id="robot-a",
            cloud_url="wss://example.test",
            device_token="test-only",
            database_path=tmp_path / "agent.db",
            socket_path=tmp_path / "agent.sock",
            ros_video_topic="/camera/color/image_raw",
        )
    )
    assert binding.session() is None


async def test_unresponsive_camera_exhausts_and_really_stops(tmp_path):
    from vehicle_core.module_recovery import RecoveryLedger

    children = []

    async def start(component):
        child = await asyncio.create_subprocess_exec(
            sys.executable, "-c", "import time; time.sleep(60)"
        )
        children.append(child)
        return child

    async def stop(child):
        if child.returncode is None:
            child.terminate()
        await child.wait()

    ledger = RecoveryLedger(tmp_path / "camera.json", run_id="a" * 32)

    async def probe(module):
        return ledger.progress(module) is None  # A real ready response, then a failed probe.

    owner = CameraDemand(start=start, stop=stop, recovery=ledger, probe=probe)
    task = asyncio.create_task(owner.run())
    try:
        owner.request("camera.acquire", "viewer")
        deadline = asyncio.get_running_loop().time() + 15
        while ledger.state("camera_capture").phase != "exhausted":
            assert asyncio.get_running_loop().time() < deadline
            await asyncio.sleep(0.01)
        assert len(children) == 4
        assert all(child.returncode is not None for child in children)
        assert ledger.state("camera_capture").retries_used == 3
        owner.request("camera.release", "viewer")
        from senior_contracts.wire import ModuleRestartBody

        state = ledger.state("camera_capture")
        receipt = ledger.restart(
            ModuleRestartBody(
                module_id="camera_capture",
                restart_id="r1",
                expected_service_run_id="a" * 32,
                expected_owner_epoch=state.owner_epoch,
                expected_state_revision=state.state_revision,
            )
        )
        assert receipt.status == "accepted"
        await asyncio.sleep(0.1)
        assert len(children) == 4
        assert ledger.result("r1").status == "pending"
    finally:
        await owner.close()
        await task


async def test_compression_starts_after_capture_owner_without_waiting_for_frames(tmp_path):
    from vehicle_core.module_recovery import RecoveryLedger

    children = {}

    async def start(component):
        if component == "jpeg":
            assert children["capture"].returncode is None
        child = await asyncio.create_subprocess_exec(
            sys.executable, "-c", "import time;time.sleep(60)"
        )
        children[component] = child
        return child

    async def stop(child):
        if child.returncode is None:
            child.terminate()
        await child.wait()

    ledger = RecoveryLedger(tmp_path / "camera.json", run_id="a" * 32)
    owner = CameraDemand(start=start, stop=stop, recovery=ledger)
    running = asyncio.create_task(owner.run())
    try:
        owner.request("camera.acquire", "viewer", ["jpeg"])
        await wait_until(lambda: "jpeg" in children)
        capture = children["capture"]
        assert ledger.progress("camera_capture") is None
        assert ledger.state("camera_jpeg").retries_used == 0
        assert ledger.state("camera_jpeg").owner_epoch == 1
        assert capture.returncode is None
    finally:
        await owner.close()
        await running


@pytest.mark.parametrize("outcome", ["response", "new_frame", "exit"])
async def test_camera_probe_does_not_replace_current_or_delay_exit(tmp_path, outcome):
    from vehicle_core.module_recovery import RecoveryLedger

    module = "camera_capture"
    ledger = RecoveryLedger(tmp_path / "camera.json", run_id="a" * 32)
    checking, finish, reaped = asyncio.Event(), asyncio.Event(), asyncio.Event()
    children = []

    async def start(component):
        child = await asyncio.create_subprocess_exec(
            sys.executable, "-c", "import time; time.sleep(60)"
        )
        children.append(child)
        return child

    async def stop(child):
        if child.returncode is None:
            child.terminate()
        await child.wait()
        reaped.set()

    async def probe(target):
        assert target == module
        if ledger.progress(target) is None:
            return True
        checking.set()
        await finish.wait()
        return outcome == "response"

    owner = CameraDemand(start=start, stop=stop, recovery=ledger, probe=probe)
    running = asyncio.create_task(owner.run())
    try:
        owner.request("camera.acquire", "viewer")
        await asyncio.wait_for(checking.wait(), 3)
        epoch = ledger.state(module).owner_epoch
        baseline = ledger.progress(module)
        if outcome == "exit":
            children[0].terminate()
            await asyncio.wait_for(reaped.wait(), 1)
            assert not finish.is_set()
            assert ledger.state(module).phase == "backoff"
        else:
            if outcome == "new_frame":
                owner.record_frame(time.monotonic(), 1, owner_epoch=epoch)
            finish.set()
            await wait_until(lambda: ledger.progress(module) is not baseline)
            await asyncio.sleep(0.3)
            assert not reaped.is_set()
            assert len(children) == 1 and children[0].returncode is None
            assert ledger.state(module).owner_epoch == epoch
    finally:
        await owner.close()
        await running


async def test_unproven_component_cleanup_keeps_camera_owner_and_siblings_alive(tmp_path):
    from vehicle_core.module_recovery import RecoveryLedger
    from vehicle_core.owned_processes import OwnedCleanupBlocked

    children = {name: [] for name in ("capture", "jpeg", "depth_compressed")}
    may_cleanup = asyncio.Event()
    blocked = asyncio.Event()

    async def start(component):
        assert all(child.returncode is not None for child in children[component])
        child = await asyncio.create_subprocess_exec(
            sys.executable, "-c", "import time;time.sleep(60)"
        )
        children[component].append(child)
        return child

    async def stop(child):
        if children["jpeg"] and child is children["jpeg"][0] and not may_cleanup.is_set():
            blocked.set()
            raise OwnedCleanupBlocked("temporarily unproven")
        if child.returncode is None:
            child.terminate()
        await child.wait()

    ledger = RecoveryLedger(tmp_path / "camera.json", run_id="a" * 32)

    async def probe(module):
        return module != "camera_jpeg" or ledger.progress(module) is None

    owner = CameraDemand(start=start, stop=stop, recovery=ledger, probe=probe)
    running = asyncio.create_task(owner.run())
    try:
        owner.request("camera.acquire", "viewer", ["jpeg", "depth_compressed"])
        await wait_until(lambda: children["jpeg"] and children["depth_compressed"])
        first = children["jpeg"][0]
        await asyncio.wait_for(blocked.wait(), 2)
        await asyncio.sleep(0.05)
        assert not running.done(), "cleanup failure ended the sole camera manager"
        assert owner._children["jpeg"] is first
        assert first.returncode is None
        assert len(children["jpeg"]) == 1
        assert children["capture"][0].returncode is None
        assert children["depth_compressed"][0].returncode is None
        assert ledger.state("camera_jpeg").phase == "cleanup_blocked"
        assert ledger.state("camera_jpeg").retries_used == 0
        may_cleanup.set()
        owner._wake.set()
        for _ in range(350):
            if len(children["jpeg"]) == 2:
                break
            await asyncio.sleep(0.01)
        assert len(children["jpeg"]) == 2
        assert ledger.state("camera_jpeg").retries_used == 1
        assert len(children["capture"]) == len(children["depth_compressed"]) == 1
    finally:
        may_cleanup.set()
        await owner.close()
        await asyncio.gather(running, return_exceptions=True)
        for group in children.values():
            for child in group:
                if child.returncode is None:
                    child.terminate()
                await child.wait()
