"""Real manager/catalog/waypoint/checkpoint assembly; native ROS bytes are synthetic here."""

import asyncio
import base64
import hashlib
import json
import math
import tempfile
import time
import uuid
from pathlib import Path
from types import SimpleNamespace

import pytest
from senior_contracts.wire import validate_envelope
from senior_mapping.backend_messages import (
    BACKEND_REQUEST,
    BackendGateReply,
    BackendGateRequest,
    BackendPendingReply,
    BackendReferenceRequest,
    BackendReply,
    BackendRequest,
    BackendStartReply,
    BackendStatusReply,
    BackendTransferReply,
    ScanChannelInfo,
    TransferReceipt,
    exchange_backend,
)
from senior_mapping.messages import GraphObservation
from senior_robot.agent_adapter import AdapterCore
from test_agent import rig as rig
from vehicle_manager.agent.local_clients import LocalClient
from vehicle_manager.agent.mapping_catalog import mapping_requests
from vehicle_manager.storage.bindings import Database
from vehicle_manager.storage.domain_bindings import WaypointStore

from vehicle_core.errors import DomainError
from vehicle_core.ipc import IpcClient, IpcServer
from vehicle_core.ipc_models import IpcFailure, IpcSuccess
from vehicle_core.map_messages import (
    ActiveMapRequest,
    CatalogRequest,
    ManifestRequest,
    MapCalibrationRequest,
    MapCreateRequest,
    MapExportRequest,
    MapHomeRequest,
    MapTargetRequest,
    TileRequest,
)
from vehicle_core.state_messages import PoseRequest, StateRequest
from vehicle_core.values import Pose2D


async def test_adapter_reads_independent_wheel_and_raw_scan_without_a_map(monkeypatch):
    import sys

    from senior_robot.local_observations import bind_local_observations
    from senior_sensor_ingress import native_receipt

    from vehicle_core.sample_time import SampleTime

    now = time.monotonic_ns()
    clock = [now]
    sec, nanosec = divmod(now, 1_000_000_000)
    stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
    sample = SampleTime(now, now, now, now, 1)
    info = {
        "native_receipt_authenticated": True,
        "publisher_gid": b"wheel",
        "receipt_boot_id": "receipt",
        "receipt_generation": 1,
        "receipt_sequence": 1,
        "sample_time": sample,
    }
    subscriptions = {}

    def subscribe(node, message_type, topic, callback, **options):
        subscriptions[topic] = (callback, options)

    monkeypatch.setitem(sys.modules, "nav_msgs.msg", SimpleNamespace(Odometry=object))
    monkeypatch.setitem(
        sys.modules, "senior_interfaces.msg", SimpleNamespace(BoundedRawLaserScan=object)
    )
    monkeypatch.setattr(native_receipt, "subscribe", subscribe)
    ingress = bind_local_observations(
        object(),
        wheel_topic="/wheel/odom",
        wheel_writer="wheel",
        wheel_namespace="/robot",
    )
    wheel_input, wheel_options = subscriptions["/wheel/odom"]
    scan_input, scan_options = subscriptions["/safety/raw/scan"]
    assert wheel_options["qos"] == scan_options["qos"] == "sensor-exact"
    assert (wheel_options["writer"], wheel_options["namespace"]) == ("wheel", "/robot")
    assert (scan_options["writer"], scan_options["namespace"]) == ("scan_receipt", "/")
    wheel = SimpleNamespace(
        header=SimpleNamespace(frame_id="odom_combined"),
        child_frame_id="base_footprint",
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=1.25, y=-0.5),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        ),
    )
    scan = SimpleNamespace(
        capture=SimpleNamespace(
            stamp=stamp,
            received_ros=stamp,
            received_steady_ns=now,
            sample_steady_ns=now,
            clock_generation=1,
            frame_id="laser",
            raw_gid=b"laser".hex(),
            bridge_gid=b"bridge".hex(),
            source_epoch="laser-epoch",
            bridge_boot_id="scan-receipt",
            capture_generation=1,
            sequence=1,
            valid=True,
            reason="",
        ),
        angle_min=0.0,
        angle_increment=0.25,
        range_min=0.1,
        range_max=8.0,
        ranges=[1.0, float("inf"), 2.0],
    )

    def state():
        from vehicle_core.state_messages import StateReply

        return StateReply(
            v=1,
            ok=True,
            sampled_at=now / 1e9,
            localized=False,
            safety_clear=False,
            manual_driving=False,
            map_id=None,
            reference_revision=None,
            execution_status="idle",
        )

    core = AdapterCore(
        robot_id="r1",
        submit=lambda **_: None,
        disconnect=lambda _: None,
        request_exit=lambda: None,
        state_provider=state,
        local_observations=lambda: ingress.current(clock[0]),
    )
    wheel_input(wheel, info)
    scan_info = dict(info, publisher_gid=b"bridge")
    scan_input(scan, scan_info)
    original = await core.handle({"v": 1, "type": "state.get"})
    assert "local_observations" not in original.model_dump(mode="json")
    request = {"v": 1, "type": "state.get", "local_observations": True}
    both = await core.handle(request)
    assert both.map_id is None and not both.localized and not both.navigation_ready
    assert both.local_observations.odometry.frame == "odom_combined"
    assert both.local_observations.odometry.child_frame == "base_footprint"
    assert both.local_observations.odometry.pose.x == 1.25
    assert both.local_observations.lidar.frame == "laser"
    assert len(both.local_observations.lidar.points) == 4
    assert both.local_observations.lidar.stamp_ns == str(now)
    from vehicle_manager.agent.ipc_state import IpcState

    from vehicle_core.ipc import _encode

    class AdapterTransport:
        async def exchange(self, message):
            reply = await core.handle(json.loads(_encode(message)[4:]))
            return json.loads(_encode(reply)[4:])

    projected = await IpcState(LocalClient(AdapterTransport())).read()
    assert not projected.localized and projected.robot_pose is None and not projected.scan_points
    assert projected.local_observations == both.local_observations

    scan.capture.valid = False
    scan.capture.sequence += 1
    scan_input(scan, dict(scan_info, publisher_gid=b"foreign", sample_time=None))
    assert (await core.handle(request)).local_observations.lidar is not None
    scan_input(scan, dict(scan_info, sample_time=None))
    wheel_only = await core.handle(request)
    assert wheel_only.local_observations.odometry is not None
    assert wheel_only.local_observations.lidar is None
    scan.capture.valid = True
    scan.capture.sequence += 1
    wheel_options["invalidate"]()
    # A repeated device measurement cannot revive either lane after withdrawal.
    ingress.wheel(wheel, dict(info, receipt_sequence=2))
    ingress.scan(scan, scan_info)
    assert (await core.handle(request)).local_observations is None
    next_ns = now + 1_000_000
    clock[0] = next_ns
    next_sample = SampleTime(next_ns, next_ns, next_ns, next_ns, 1)
    ingress.scan(scan, dict(scan_info, sample_time=next_sample))
    lidar_only = await core.handle(request)
    assert lidar_only.local_observations.lidar is not None
    assert lidar_only.local_observations.odometry is None
    assert ingress.current(now + 1_001_000_001) is None


async def test_adapter_fits_both_native_and_qualified_scan_previews_in_one_state_frame(monkeypatch):
    from senior_contracts.snapshot import (
        LocalLidar,
        LocalObservations,
        ScanLayerPayload,
        ScanPointPayload,
    )
    from senior_contracts.wire import MapRefPayload
    from senior_localization.live_mapping_reference import DisplayObservation, LiveMappingReference
    from senior_mapping.shared_scan import ScanKey

    from vehicle_core.ipc import MAX_FRAME, _encode
    from vehicle_core.state_messages import StateReply

    reference = LiveMappingReference(SimpleNamespace())
    points = [(1.2345678901234567e30 + i, -8.765432109876543e31 - i) for i in range(96)]
    reference._display = DisplayObservation(
        ScanKey("slam", "bridge", "source", 1, 1, "raw", "relay", 1),
        "b" * 64,
        10.0,
        10.5,
        96,
        tuple((i, 1.0, point) for i, point in enumerate(points)),
    )
    scan_points = [ScanPointPayload(x=x, y=y) for x, y in points]
    local = LocalObservations(
        lidar=LocalLidar(
            frame="laser",
            source_id="a" * 64,
            sequence=1,
            stamp_ns="10000000000",
            sampled_at=10.0,
            expires_at=11.0,
            remaining_s=0.9,
            points=[coord for point in points for coord in point],
        )
    )

    def state():
        return StateReply(
            v=1,
            ok=True,
            sampled_at=10.0,
            localized=True,
            safety_clear=False,
            manual_driving=False,
            map_id="map",
            reference_revision=1,
            execution_status="idle",
            map_generation="generation",
            localization_generation="generation",
            scan_points=scan_points,
            scan_layer=ScanLayerPayload(
                map_ref=MapRefPayload(map_id="map", reference_revision=1),
                map_generation="generation",
                backend_boot="slam",
                source_id="b" * 64,
                sequence=1,
                sampled_at=10.0,
                expires_at=10.5,
                remaining_s=0.5,
                hit_count=96,
                preview_count=96,
                display_mode="preview",
                valid=True,
            ),
        )

    unbounded = state()
    unbounded.local_observations = local
    assert (
        len(json.dumps(unbounded.model_dump(mode="json"), separators=(",", ":")).encode())
        > MAX_FRAME
    )
    encoded = []
    dump = StateReply.model_dump

    def count_dump(state, **kwargs):
        encoded.append(None)
        return dump(state, **kwargs)

    monkeypatch.setattr(StateReply, "model_dump", count_dump)
    core = AdapterCore(
        robot_id="r1",
        submit=lambda *_: None,
        disconnect=lambda _: None,
        request_exit=lambda: None,
        state_provider=state,
        state_preview=reference.resize_preview,
        local_observations=lambda: local,
    )
    request = {"v": 1, "type": "state.get", "local_observations": True}
    reply = await core.handle(request)
    assert 2 <= len(encoded) <= 4
    assert len(_encode(reply)) - 4 <= MAX_FRAME
    assert (
        reply.scan_layer.valid and 0 < len(reply.scan_points) == reply.scan_layer.preview_count < 96
    )
    assert 0 < len(reply.local_observations.lidar.points) // 2 < 96
    map_metadata = unbounded.scan_layer.model_dump(exclude={"preview_count"})
    assert reply.scan_layer.model_dump(exclude={"preview_count"}) == map_metadata
    lidar_metadata = local.lidar.model_dump(exclude={"points"})
    assert reply.local_observations.lidar.model_dump(exclude={"points"}) == lidar_metadata
    local.lidar.points = list(points[0])
    encoded.clear()
    reply = await core.handle(request)
    assert len(encoded) == 1
    assert len(reply.scan_points) == 96 and len(reply.local_observations.lidar.points) == 2
    assert len(_encode(reply)) - 4 <= MAX_FRAME


async def test_task5_workspace_direct_socket_returns_identical_owner_data():
    from senior_mapping.workspace import WorkspaceGrid, WorkspaceMap
    from vehicle_manager.agent.local_clients import LocalClient

    from vehicle_core.map_messages import ActiveMapRequest, ManifestRequest, TileRequest
    from vehicle_core.values import MapRef

    grid = WorkspaceGrid(
        MapRef("owner-map", 2),
        "grid-cut",
        2,
        2,
        0.05,
        Pose2D(1.0, 2.0, 0.0),
        bytes([0, 100, 255, 0]),
        display_only=True,
        waypoint_writes=True,
    )
    owner = WorkspaceMap(lambda: grid)
    core = AdapterCore(
        robot_id="r1",
        submit=lambda *_: None,
        disconnect=lambda _: None,
        request_exit=lambda: None,
        workspace_map=owner,
    )
    active = ActiveMapRequest(v=1)
    manifest = ManifestRequest(v=1, map_id="owner-map", reference_revision=2)
    tile = TileRequest(
        v=1, map_id="owner-map", reference_revision=2, grid_id="grid-cut", tile_x=0, tile_y=0
    )
    with tempfile.TemporaryDirectory(prefix="task5-map-", dir="/tmp") as raw:
        server = IpcServer(Path(raw) / "m.sock", typed_handler=core.handle)
        transport = IpcClient(Path(raw) / "m.sock")
        client = LocalClient(transport)
        await server.start()
        try:
            assert owner.active(active) == await client.active(active)
            assert owner.manifest(manifest) == await client.manifest(manifest)
            assert owner.tile(tile) == await client.tile(tile)
            direct = await core.handle(tile.model_dump(mode="json"))
            assert direct == await client.tile(tile)
            assert direct.v == 1
            assert direct.model_dump(mode="json")["map_ref"] == {
                "map_id": "owner-map",
                "reference_revision": 2,
            }
        finally:
            await client.close()
            await server.close()


def admitted_profile():
    from dataclasses import replace

    from test_scan_geometry import synthetic_profile

    return replace(synthetic_profile(), profile_id="synthetic-admitted")


class NativeFixture:
    def __init__(self, root):
        self.root = root
        self.root.mkdir(mode=0o700)
        self.boot = ""
        self.sequence = 0
        self.anchors = []
        self.started = 0
        self.seeds = []
        self.misaligned = False
        self.corrected = False
        self.cuts = {}
        from senior_localization.live_mapping_reference import LiveMappingReference

        self.reference = LiveMappingReference(SimpleNamespace(task_motion_allowed=lambda **_: True))
        from senior_mapping.navigation_bridge import NativeNavigationBridge

        self.navigation = NativeNavigationBridge(SimpleNamespace(), self.reference, None)
        self.pose_sequence = 0
        self.raster = None
        self.coverage_roles = {"global", "local"}
        self.receipt_cycle = 0
        self.selection_observations = []
        self.navigation._publish_fixed_grid = lambda grid: None
        self.navigation._publish_current = lambda *args: None
        self.navigation.host_boot_id = "host"
        self.navigation.contract = dict(
            contract_directory=str(self.root),
            run_nonce="fixture",
            global_instance_permit="g",
            local_instance_permit="l",
        )

    async def exchange(self, request):
        return await self.backend(BACKEND_REQUEST.validate_python(request.model_dump(mode="json")))

    async def notify(self, request):
        raise AssertionError("mapping has no intent notifications")

    async def close(self):
        pass

    def transfer(self, cut):
        path = self.root / "transfer.json"
        payload = json.dumps(cut).encode()
        path.write_bytes(payload)
        path.chmod(0o600)
        return TransferReceipt(path=str(path), sha256=hashlib.sha256(payload).hexdigest())

    def wire_transfer(self, cut) -> BackendTransferReply:
        receipt = self.transfer(cut)
        return BackendTransferReply(v=1, path=receipt.path, sha256=receipt.sha256)

    async def backend(self, request: BackendRequest) -> BackendReply:
        action = request.type.removeprefix("map.backend.")
        if action == "status":
            return BackendStatusReply(v=1, stopped=True)
        if action == "start":
            self.started += 1
            self.seeds.append(request.seed)
            self.boot, self.sequence = str(uuid.uuid4()), 0
            self.cuts.clear()
            self.pose_sequence = 0
            self.navigation.begin(self.boot)
            from senior_mapping.shared_scan import LatestScanSlot

            if self.navigation.slot is not None:
                self.navigation.slot.close()
            self.navigation.slot = LatestScanSlot(
                self.root / "latest.json",
                nonce="fixture",
                backend_boot=self.boot,
                host_boot_id="host",
            )
            self.anchors = (
                json.loads(Path(request.prefix + ".posegraph").read_text())
                if request.prefix
                else []
            )
            return BackendStartReply(
                v=1,
                boot_id=self.boot,
                loaded=self.transfer(self.cut()),
                map_frame="map",
                odom_frame="odom",
                lidar_frame="laser",
                qualified_scan_schema=1,
                qualified_scan_path=str(self.navigation.slot.path),
                qualified_scan_nonce="fixture",
                host_boot_id="host",
            )
        if action == "stop":
            if self.navigation.slot is not None:
                self.navigation.slot.close()
                self.navigation.slot = None
            self.reference.withdraw()
            return IpcSuccess(
                v=1,
            )
        assert request.boot_id == self.boot
        if action == "grid":
            if self.corrected and self.sequence == 4:
                # A real raster RPC yields after the corrected graph commit becomes visible.
                await asyncio.sleep(0.02)
            self.raster = dict(
                boot_id=self.boot,
                sequence=self.sequence,
                grid_id="native-fixture-raster",
                width=20,
                height=20,
                resolution=0.1,
                origin=[-1.0, -1.0, 0.0],
                cells_b64=base64.b64encode(bytes(400)).decode(),
            )
            return self.wire_transfer(self.raster)
        if action == "reference":
            if not request.active:
                self.navigation.withdraw()
                return IpcSuccess(
                    v=1,
                )
            if request.navigation_selected is True:
                before = (self.reference.grid() is not None, self.reference._navigation_covered())
                self.navigation.authorize(request)
                self.selection_observations.append((before, self.reference._authorization))
            else:
                self.navigation.authorize(request)
            return IpcSuccess(
                v=1,
            )
        if action == "install_fixed":
            from senior_mapping.ros_runtime import _read_fixed_transfer

            ack = self.navigation.install_fixed(
                _read_fixed_transfer(request.path, request.sha256),
                graph_cut=self.navigation._cut,
            )
            if request.coverage_reason == "coverage_limit":
                self.navigation.authorize(
                    BackendReferenceRequest(
                        v=1,
                        boot_id=request.boot_id,
                        active=True,
                        sequence=self.navigation._cut["sequence"],
                        map_id=request.map_id,
                        reference_revision=request.reference_revision,
                        generation=request.generation,
                        acceptance_floor_steady_ns=request.acceptance_floor_steady_ns,
                        coverage_reason=request.coverage_reason,
                    )
                )
            return ack
        if action == "gate":
            return BackendGateReply(v=1, sequence=self.sequence)
        if action == "next":
            self.emit_scan()
            if getattr(self, "pending_graph", False):
                return BackendPendingReply(v=1, pending=True)
            sequence = request.sequence
            if sequence in self.cuts:
                return self.wire_transfer(self.cuts[sequence])
            assert sequence == self.sequence + 1
            if self.sequence >= 4:
                return BackendPendingReply(v=1, pending=True)
            self.sequence += 1
            self.anchors.append(dict(id=len(self.anchors), x=0.0, y=0.0, yaw=0.0))
            if self.corrected and (self.sequence >= 4 or self.started > 1):
                for row in self.anchors:
                    row["yaw"] = 0.15
            self.navigation.observe_cut(self.cut())
            self.cuts[sequence] = json.loads(json.dumps(self.cut()))
            return self.wire_transfer(self.cuts[sequence])
        if action == "capture":
            if getattr(self, "fail_capture", False):
                return IpcFailure(v=1, error="operation_unknown")
            slot = self.root / "capture"
            slot.mkdir(mode=0o700)  # Native CaptureDirectory reserves one directory per pair.
            prefix = slot / "graph"
            data = [json.dumps(self.anchors).encode(), b"synthetic Karto dataset"]
            for suffix, payload in zip((".posegraph", ".data"), data, strict=True):
                Path(str(prefix) + suffix).write_bytes(payload)
            if getattr(self, "extra_capture_file", False):
                (slot / "unexpected").write_text("must not be removed")
            cut = self.cut()
            cut.update(
                prefix=str(prefix),
                pair_digest=hashlib.sha256(
                    b"".join(hashlib.sha256(p).digest() for p in data)
                ).hexdigest(),
            )
            return self.wire_transfer(cut)
        raise AssertionError(request.type)

    def scan_capture(self):
        from senior_perception.vision.raw_capture import capture_from_message

        now = time.monotonic_ns()
        ros = time.time_ns()
        stamp = SimpleNamespace(sec=ros // 10**9, nanosec=ros % 10**9)
        header = SimpleNamespace(
            valid=True,
            stamp=stamp,
            received_ros=stamp,
            received_steady_ns=now,
            sample_steady_ns=now,
            clock_generation=1,
            bridge_boot_id=self.boot,
            source_epoch=self.boot,
            capture_generation=1,
            raw_gid="synthetic-raw",
            bridge_gid="synthetic-bridge",
            sequence=self.pose_sequence,
            frame_id="laser",
            reason="",
        )
        return capture_from_message(header), header

    def emit_scan(self):
        if self.navigation.slot is None or self.navigation._authorized is None:
            return
        from senior_mapping.shared_scan import Beam, QualifiedScan, ScanKey

        self.pose_sequence += 1
        capture, header = self.scan_capture()
        beams = tuple(
            Beam(
                i,
                (0.0, 0.0),
                (0.5 * math.cos(-3.14 + i * 6.28 / 60), 0.5 * math.sin(-3.14 + i * 6.28 / 60)),
                "hit",
            )
            for i in range(60)
        )
        self.navigation.observe_scan(
            QualifiedScan(
                ScanKey.of(self.boot, capture),
                capture,
                "synthetic-admitted",
                Pose2D(0, 0, 0),
                beams,
                capture.time.sample_steady_ns + 500_000_000,
                "host",
            ),
            header,
        )
        self.navigation.slot.flush()
        self.complete_costmaps()

    def complete_costmaps(self):
        """Explicit synthetic Nav2 results; these never claim installed layer coverage."""
        from senior_mapping.shared_scan import CurrentLayerCoverage

        self.receipt_cycle += 1
        auth = self.reference._authorization
        scan = self.navigation._scan
        if auth is None or scan is None or not auth.lease_until_steady_ns:
            return
        now = time.monotonic_ns()
        for role in self.coverage_roles:
            self.reference.observe_costmap_coverage(
                role,
                CurrentLayerCoverage(
                    run_nonce=auth.run_nonce,
                    host_boot_id=auth.host_boot_id,
                    owner_instance=auth.owner_instance,
                    authority_epoch=auth.authority_epoch,
                    role=role,
                    role_instance_permit=getattr(auth, role + "_instance_permit"),
                    plugin_instance=role,
                    cycle=self.receipt_cycle,
                    status="ready",
                    map_id=auth.map_id,
                    reference_revision=auth.reference_revision,
                    reference_generation=auth.reference_generation,
                    backend_boot=auth.backend_boot,
                    key=scan.key,
                    sample_steady_ns=scan.capture.time.sample_steady_ns,
                    scan_deadline_steady_ns=scan.valid_until_steady_ns,
                    coverage_domain_epoch=auth.coverage_domain_epoch,
                    geometry=auth.geometry,
                    expected_fixed_revision=auth.fixed_revision,
                    expected_grid_id=auth.expected_grid_id,
                    cycle_started_steady_ns=now,
                    cycle_completed_steady_ns=now,
                    valid_until_steady_ns=auth.lease_until_steady_ns,
                    master_frame="map",
                    master_geometry=auth.geometry,
                    updated_bounds=(-1.0, -1.0, 1.0, 1.0),
                    global_all_hits_covered=True,
                    local_in_window_hits_covered=True,
                    transform_valid=True,
                    cleanup_complete=True,
                ),
            )

    def cut(self):
        from dataclasses import asdict

        return dict(
            capture=asdict(self.scan_capture()[0]),
            boot_id=self.boot,
            sequence=self.sequence,
            odom_frame="odom",
            map_frame="map",
            anchors=self.anchors,
            keyframe_id=len(self.anchors) - 1,
            stamp=self.sequence * 0.6,
            sensor=[
                0.0,
                0.0,
                0.15 if self.corrected and (self.sequence >= 4 or self.started > 1) else 0.0,
            ],
            angle_min=-3.14,
            angle_increment=6.28 / 60,
            range_min=0.1,
            range_max=10.0,
            ranges=[2.0 if self.misaligned else 0.5] * 60,
            odom=[0.0, 0.0, 0.0],
        )


async def test_native_graph_consumes_single_slot_before_the_next_capture(tmp_path):
    from senior_mapping.native_session import NativeGraph

    from vehicle_core.values import MapRef

    native = NativeFixture(tmp_path / "native")
    native.boot = "boot"
    graph = NativeGraph(native, MapRef("map", 1))
    graph.boot = native.boot
    snapshot = SimpleNamespace(anchors=(), fixed=None)
    await graph.capture_consistent(tmp_path / "first", lambda: snapshot)
    await graph.capture_consistent(tmp_path / "second", lambda: snapshot)
    assert not (native.root / "capture").exists()
    for name in ("graph.posegraph", "graph.data"):
        assert (tmp_path / "first" / name).read_bytes() == (tmp_path / "second" / name).read_bytes()
    assert (tmp_path / "first" / "native-proof.json").is_file()
    assert (tmp_path / "second" / "native-proof.json").is_file()


async def test_native_graph_does_not_remove_an_unknown_slot_file(tmp_path):
    from senior_mapping.native_session import NativeGraph

    from vehicle_core.values import MapRef

    native = NativeFixture(tmp_path / "native")
    native.boot = "boot"
    native.extra_capture_file = True
    graph = NativeGraph(native, MapRef("map", 1))
    graph.boot = native.boot
    with pytest.raises(OSError):
        await graph.capture_consistent(
            tmp_path / "copy", lambda: SimpleNamespace(anchors=(), fixed=None)
        )
    assert (native.root / "capture" / "unexpected").read_text() == "must not be removed"


@pytest.fixture
async def native_pair(tmp_path):
    native = NativeFixture(tmp_path / "native")
    core = AdapterCore(
        robot_id="r1",
        submit=lambda **_: None,
        disconnect=lambda _: None,
        request_exit=lambda: None,
        mapping=native,
        state_provider=lambda: native.reference.state("idle", navigation_ready=True),
        pose_provider=native.reference.pose_reply,
    )
    with tempfile.TemporaryDirectory(prefix="mapping-", dir="/tmp") as directory:
        socket = Path(directory) / "m.sock"
        server, client = (
            IpcServer(socket, typed_handler=core.handle),
            IpcClient(socket, timeout_ms=5000),
        )
        await server.start()
        try:
            yield native, client
        finally:
            await client.close()
            await server.close()


async def test_owned_mapping_workspace_reads_active_manifest_and_tile(tmp_path, native_pair):
    from dataclasses import asdict

    from vehicle_manager.agent.workspace_bindings import WorkspaceReader
    from vehicle_manager.storage.domain_bindings import TaskStore

    native, client = native_pair
    async with Database(tmp_path / "robot.db") as database:
        tasks = TaskStore(database, robot_id="r1")
        points = WaypointStore(database, robot_id="r1")
        await tasks.prepare()
        await points.prepare()
        managed = await mapping_requests(
            database,
            LocalClient(client),
            LocalClient(client),
            robot_id="r1",
            root=tmp_path / "maps",
            waypoints=points,
            checkpoint_delay_s=0.05,
        )
        managed._runtime.backend.geometry_profile = admitted_profile()
        running = asyncio.create_task(managed.run())
        try:
            for _ in range(100):
                if ((await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json"))[
                    "runtime_available"
                ]:
                    break
                await asyncio.sleep(0.01)
            created = (
                await managed.map_write(
                    MapCreateRequest(
                        v=1, operation_id="workspace-map", name="仓库", expected_generation=0
                    )
                )
            ).model_dump(mode="json")
            assert created["ok"], created
            for _ in range(200):
                # Freeze only after the complete ingest has left its update boundary.
                async with managed._runtime._updates:
                    session = managed._runtime._session
                    grid = managed._runtime.grid()
                    if grid is not None and session is not None and session.graph.sequence == 4:
                        # run() has no cancellation cleanup requiring _updates; a pending
                        # lock acquisition is cancelled before it can start another ingest.
                        running.cancel()
                        await asyncio.gather(running, return_exceptions=True)
                        break
                await asyncio.sleep(0.01)
            else:
                raise AssertionError("owned mapping raster did not become available")

            assert managed._runtime.owns_reference
            grid = managed._runtime.grid()
            assert grid is not None
            catalog = (await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json")
            ref = catalog["selection"]["map_ref"]
            assert asdict(grid.map_ref) == ref
            reader = WorkspaceReader("r1", tasks, points, managed)

            def command(kind, *, raster_sequence=None, **fields):
                claims = (
                    {}
                    if raster_sequence is None
                    else {
                        "raster_owner": {
                            "epoch": 2,
                            "controller_generation": 1,
                            "active_controllers": [1],
                            "sequence": raster_sequence,
                        },
                    }
                )
                return validate_envelope(
                    json.dumps(
                        dict(
                            v=1,
                            type=kind,
                            robot_id="r1",
                            session_id="web",
                            request_id=kind,
                            seq=1,
                            connection_epoch=2,
                            expires_at=time.time() + 5,
                            payload=dict(map_ref=ref, **fields),
                            **claims,
                        )
                    ).encode(),
                    "r1",
                )

            assert await reader.active_map() == grid.map_ref
            manifest = (await reader.read(command("map.manifest"))).model_dump(mode="json")
            assert manifest["robot_id"] == "r1"
            assert manifest["map_ref"] == ref
            assert manifest["grid_id"] == grid.grid_id
            assert (manifest["width"], manifest["height"]) == (grid.width, grid.height)
            assert manifest["resolution"] == grid.resolution
            assert manifest["origin"] == asdict(grid.origin)
            assert manifest["tile_size"] == 32
            assert manifest["raster_version"] == 1
            assert "raster_page" not in manifest

            tile = (
                await reader.read(
                    command("map.tile", grid_id=manifest["grid_id"], tile_x=0, tile_y=0)
                )
            ).model_dump(mode="json")
            assert tile["robot_id"] == "r1"
            assert tile["map_ref"] == ref
            assert tile["grid_id"] == manifest["grid_id"]
            assert (tile["tile_x"], tile["tile_y"]) == (0, 0)
            width, height = min(32, grid.width), min(32, grid.height)
            assert (tile["width"], tile["height"]) == (width, height)
            assert tile["cells"] == [
                -1 if cell == 255 else cell
                for row in range(height)
                for cell in grid.cells[row * grid.width : row * grid.width + width]
            ]
            # The same owned cut must carry its version before any server adapter sees it.
            from senior_mapping.workspace import WorkspaceMap

            from vehicle_core.map_messages import (
                VersionedActiveMapReply,
                VersionedManifestReply,
                VersionedTileReply,
            )

            direct_manifest = await managed.manifest(
                ManifestRequest(
                    v=1,
                    map_id=grid.map_ref.map_id,
                    reference_revision=grid.map_ref.reference_revision,
                )
            )
            assert isinstance(direct_manifest, VersionedManifestReply) and direct_manifest.v == 1
            assert "raster_version" not in direct_manifest.model_dump(mode="json")
            direct_tile = await managed.tile(
                TileRequest(
                    v=1,
                    map_id=grid.map_ref.map_id,
                    reference_revision=grid.map_ref.reference_revision,
                    grid_id=grid.grid_id,
                    tile_x=0,
                    tile_y=0,
                )
            )
            assert isinstance(direct_tile, VersionedTileReply) and direct_tile.v == 1
            with tempfile.TemporaryDirectory(prefix="owned-wire-", dir="/tmp") as directory:
                path = Path(directory) / "read.sock"
                adapter = AdapterCore(
                    robot_id="r1",
                    submit=lambda **_: None,
                    disconnect=lambda _: None,
                    request_exit=lambda: None,
                    workspace_map=WorkspaceMap(lambda: grid),
                )
                server = IpcServer(path, typed_handler=adapter.handle)
                raw_client = IpcClient(path, robot_id="r1")
                socket_client = LocalClient(raw_client)
                await server.start()
                try:
                    active = await socket_client.active(ActiveMapRequest(v=1))
                    assert isinstance(active, VersionedActiveMapReply) and active.v == 1
                    assert (
                        active.map_ref == direct_manifest.map_ref and active.grid_id == grid.grid_id
                    )
                    socket_manifest = await socket_client.manifest(
                        ManifestRequest(
                            v=1,
                            map_id=grid.map_ref.map_id,
                            reference_revision=grid.map_ref.reference_revision,
                        )
                    )
                    socket_tile = await socket_client.tile(
                        TileRequest(
                            v=1,
                            map_id=grid.map_ref.map_id,
                            reference_revision=grid.map_ref.reference_revision,
                            grid_id=grid.grid_id,
                            tile_x=0,
                            tile_y=0,
                        )
                    )
                    assert socket_manifest == direct_manifest
                    assert socket_tile == direct_tile
                    socket_reader = WorkspaceReader("r1", tasks, points, socket_client)
                    assert (await socket_reader.read(command("map.manifest"))).model_dump(
                        mode="json"
                    ) == manifest
                    assert (
                        await socket_reader.read(
                            command("map.tile", grid_id=grid.grid_id, tile_x=0, tile_y=0)
                        )
                    ).model_dump(mode="json") == tile
                    for extended_reader in (reader, socket_reader):
                        started = await extended_reader.read(
                            command("map.manifest", raster_sequence=1, raster_read={})
                        )
                        assert started.raster_page is not None
                        read_id = started.raster_page.read_id
                        assert base64.b64decode(started.raster_page.hashes)
                        fixed_tile = await extended_reader.read(
                            command(
                                "map.tile",
                                raster_sequence=2,
                                grid_id=grid.grid_id,
                                tile_x=0,
                                tile_y=0,
                                read_id=read_id,
                            )
                        )
                        assert fixed_tile.model_dump(mode="json") == tile
                        await extended_reader.read(
                            command(
                                "map.manifest",
                                raster_sequence=3,
                                raster_read={"read_id": read_id, "release": True},
                            )
                        )
                        with pytest.raises(DomainError, match="tile changed"):
                            await extended_reader.read(
                                command(
                                    "map.tile",
                                    raster_sequence=4,
                                    grid_id=grid.grid_id,
                                    tile_x=0,
                                    tile_y=0,
                                    read_id=read_id,
                                )
                            )
                finally:
                    await socket_client.close()
                    await server.close()
        finally:
            running.cancel()
            await asyncio.gather(running, return_exceptions=True)
            await managed.close()


@pytest.mark.parametrize("scenario", ["matched", "pending", "corrected"])
async def test_production_assembly_continuously_saves_and_reopens_canonical_home(
    tmp_path, native_pair, scenario
):
    native, client = native_pair
    matched = scenario != "pending"
    native.corrected = scenario == "corrected"
    database_path = tmp_path / "robot.db"
    async with Database(database_path) as database:
        points = WaypointStore(database, robot_id="r1")
        await points.prepare()
        managed = await mapping_requests(
            database,
            LocalClient(client),
            LocalClient(client),
            robot_id="r1",
            root=tmp_path / "maps",
            waypoints=points,
            checkpoint_delay_s=0.05,
        )

        managed._runtime.backend.geometry_profile = admitted_profile()
        running = asyncio.create_task(managed.run())
        for _ in range(100):
            if ((await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json"))[
                "runtime_available"
            ]:
                break
            await asyncio.sleep(0.01)
        try:
            reply = (
                await managed.map_write(
                    MapCreateRequest(v=1, operation_id="first", name="仓库", expected_generation=0)
                )
            ).model_dump(mode="json")
            assert reply["ok"]
            for _ in range(200):
                catalog = (await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json")
                if catalog["entries"][0]["version"] >= 2 and native.sequence == 4:
                    ref = catalog["entries"][0]["map_ref"]
                    view = (
                        await managed.manifest(
                            ManifestRequest(
                                v=1,
                                map_id=ref["map_id"],
                                reference_revision=ref["reference_revision"],
                            )
                        )
                    ).model_dump(mode="json")
                    live = (
                        await managed.state_requests(LocalClient(client)).state(StateRequest(v=1))
                    ).model_dump(mode="json")
                    # Receipt of cut 4 precedes publishing its qualified navigation view.
                    # During correction the production owner deliberately exposes read-only data.
                    published = (
                        not view.get("display_only", False)
                        and live.get("navigation_ready") is True
                        and live.get("map_grid_id") == view.get("grid_id")
                        and live.get("map_generation") == live.get("localization_generation")
                    )
                    # Explicit synthetic admission: wait for the C2 window so
                    # this resume regression has actual saved occupied geometry.
                    session = managed._runtime._session
                    persisted_surface = bool(session.active.fixed_snapshot(session.source).supports)
                    if (
                        published
                        and persisted_surface
                        and (
                            scenario != "corrected" or math.isclose(live["robot_pose"]["yaw"], 0.15)
                        )
                    ):
                        break
                await asyncio.sleep(0.01)
            else:
                raise AssertionError("automatic checkpoint/navigation publication did not settle")
            assert native.selection_observations
            before_selection, selected_auth = native.selection_observations[0]
            # Bootstrap basis exists without navigation permission.
            assert before_selection == (True, False)
            assert selected_auth.status == "selected" and selected_auth.lease_until_steady_ns == 0
            first = catalog["entries"][0]
            if scenario == "matched":
                destination = tmp_path / "map-transfer/authoritative.zip"
                exported = (
                    await managed.map_write(
                        MapExportRequest(
                            v=1,
                            operation_id="runtime-export",
                            map_id=first["map_ref"]["map_id"],
                            reference_revision=first["map_ref"]["reference_revision"],
                            path=str(destination),
                        )
                    )
                ).model_dump(mode="json")
                assert exported["ok"], exported
                from senior_mapping.archive import MapArchive
                from senior_mapping.references import load_snapshot

                manifest, members = MapArchive.inspect_bundle(destination)
                exported_cut = load_snapshot(members["occupancy/occupancy.json"])
                assert manifest.format_version == 2
                assert exported_cut.fixed is not None
                assert exported_cut.fixed.watermark.backend_boot == native.boot
            manifest = (
                await managed.manifest(
                    ManifestRequest(
                        v=1,
                        map_id=first["map_ref"]["map_id"],
                        reference_revision=first["map_ref"]["reference_revision"],
                    )
                )
            ).model_dump(mode="json")
            assert manifest.get("display_only", False) is False
            assert manifest["waypoint_writes"] is True
            # Checkpoint publication can withdraw coverage between these read RPCs.
            for _ in range(200):
                manifest = (
                    await managed.manifest(
                        ManifestRequest(
                            v=1,
                            map_id=first["map_ref"]["map_id"],
                            reference_revision=first["map_ref"]["reference_revision"],
                        )
                    )
                ).model_dump(mode="json")
                state = (
                    await managed.state_requests(LocalClient(client)).state(StateRequest(v=1))
                ).model_dump(mode="json")
                if (
                    state.get("navigation_ready") is True
                    and state.get("map_grid_id") == manifest["grid_id"]
                    and state.get("map_generation") == state.get("localization_generation")
                ):
                    break
                await asyncio.sleep(0.01)
            manifest_after = (
                await managed.manifest(
                    ManifestRequest(
                        v=1,
                        map_id=first["map_ref"]["map_id"],
                        reference_revision=first["map_ref"]["reference_revision"],
                    )
                )
            ).model_dump(mode="json")
            diagnostic = {
                "manifest_before": manifest,
                "manifest_after": manifest_after,
                "state": state,
                "watermark": repr(session.active.fixed_snapshot(session.source).watermark),
                "mapping_phase": managed._runtime.phase,
                "mapping_error": repr(managed._runtime.last_error),
            }
            assert state["navigation_ready"] is True, diagnostic
            assert state["localized"] is True, diagnostic
            assert state["map_generation"] == state["localization_generation"], diagnostic
            assert state["map_grid_id"] == manifest["grid_id"], diagnostic
            if scenario == "matched":
                from dataclasses import replace

                # Real manager/IPC state cannot be reopened by fresh scans or local-only success.
                native.coverage_roles = {"local"}
                previous_global = native.reference._costmaps["global"]
                native.receipt_cycle += 1
                native.reference.observe_costmap_coverage(
                    "global", replace(previous_global, cycle=native.receipt_cycle, status="invalid")
                )
                native.emit_scan()
                refused = (
                    await managed.state_requests(LocalClient(client)).state(StateRequest(v=1))
                ).model_dump(mode="json")
                assert refused["localized"] and not refused["navigation_ready"]
                native.coverage_roles = {"global", "local"}
                native.complete_costmaps()
                restored = (
                    await managed.state_requests(LocalClient(client)).state(StateRequest(v=1))
                ).model_dump(mode="json")
                assert restored["navigation_ready"]
            assert (await points.home()).waypoint.map_ref.map_id == first["map_ref"]["map_id"]
            if scenario == "matched":
                selected = ((await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json"))[
                    "selection"
                ]
                revision = await points.home_revision()
                reply = (
                    await managed.map_write(
                        MapHomeRequest(
                            v=1,
                            operation_id="home-coordinates",
                            map_id=first["map_ref"]["map_id"],
                            reference_revision=first["map_ref"]["reference_revision"],
                            expected_generation=selected["generation"],
                            expected_home_revision=revision,
                            x=0.12,
                            y=0.08,
                            yaw=0.4,
                        )
                    )
                ).model_dump(mode="json")
                assert reply["ok"], reply
                assert (await points.home()).waypoint.pose == Pose2D(0.12, 0.08, 0.4)
                assert native.anchors[-1]["x"] == 0.0
                pose = (
                    await managed.state_requests(LocalClient(client)).pose(PoseRequest(v=1))
                ).model_dump(mode="json")
                assert (pose["x"], pose["y"]) == (0.0, 0.0)

        finally:
            running.cancel()
            await asyncio.gather(running, return_exceptions=True)
            await managed.close()
        latest = ((await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json"))["entries"][
            0
        ]
    if native.corrected:
        directory = (
            tmp_path
            / "maps/checkpoints"
            / hashlib.sha256(first["map_ref"]["map_id"].encode()).hexdigest()
            / latest["checkpoint_id"]
        )
        from senior_mapping.references import load_snapshot

        saved = load_snapshot((directory / "occupancy.json").read_bytes())
        assert saved.fixed is not None
        assert all(
            math.isclose(math.hypot(x, y), 0.5, abs_tol=1e-8)
            for support in saved.fixed.supports
            for x, y in support.local_endpoints
        )
    from senior_mapping.references import load_snapshot

    saved_directory = (
        tmp_path
        / "maps/checkpoints"
        / hashlib.sha256(first["map_ref"]["map_id"].encode()).hexdigest()
        / latest["checkpoint_id"]
    )
    saved_fixed = load_snapshot((saved_directory / "occupancy.json").read_bytes()).fixed
    native.misaligned = not matched
    async with Database(database_path) as database:
        points = WaypointStore(database, robot_id="r1")
        await points.prepare()
        managed = await mapping_requests(
            database,
            LocalClient(client),
            LocalClient(client),
            robot_id="r1",
            root=tmp_path / "maps",
            waypoints=points,
            checkpoint_delay_s=0.05,
        )

        managed._runtime.backend.geometry_profile = admitted_profile()
        running = asyncio.create_task(managed.run())
        try:
            for _ in range(200):
                catalog = (await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json")
                if catalog["phase"] == ("mapping" if matched else "pending_calibration"):
                    break
                await asyncio.sleep(0.01)
            else:
                raise AssertionError((catalog, repr(managed._runtime.last_error)))
            assert catalog["selection"]["map_ref"] == first["map_ref"]
            assert (await points.home()).waypoint.id == first["home_id"]
            assert native.started == 2
            if matched:
                session = managed._runtime._session
                for _ in range(100):
                    resumed = session.active.fixed_snapshot(session.source)
                    if (
                        resumed.watermark.evidence_revision
                        >= saved_fixed.watermark.evidence_revision + 5
                    ):
                        break
                    await asyncio.sleep(0.01)
                assert {s.support_id for s in resumed.supports} == {
                    s.support_id for s in saved_fixed.supports
                }, "resume must bind current local persistent support"
                assert resumed.watermark.backend_boot != saved_fixed.watermark.backend_boot
                assert resumed.watermark.fixed_revision > saved_fixed.watermark.fixed_revision
            if scenario == "matched":
                assert (await points.home()).waypoint.pose == Pose2D(0.12, 0.08, 0.4)
            assert (await points.home()).waypoint.status == (
                "confirmed" if matched else "needs_review"
            )
            if not matched:
                original_home = (await points.home()).waypoint.pose
                native.misaligned = False
                reply = (
                    await managed.map_write(
                        MapCalibrationRequest(
                            v=1,
                            operation_id="manual-match",
                            map_id=first["map_ref"]["map_id"],
                            reference_revision=first["map_ref"]["reference_revision"],
                            expected_generation=catalog["selection"]["generation"],
                            x=0.08,
                            y=-0.03,
                            yaw=0.1,
                        )
                    )
                ).model_dump(mode="json")
                assert reply["ok"], reply
                assert native.started == 3
                assert native.seeds[-1] == [0.08, -0.03, 0.1]
                assert ((await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json"))[
                    "phase"
                ] == "mapping"
                assert (await points.home()).waypoint.pose == original_home
                assert (await points.home()).waypoint.status == "confirmed"

        finally:
            running.cancel()
            await asyncio.gather(running, return_exceptions=True)
            await managed.close()


async def test_shutdown_does_not_cancel_map_flush_at_the_motion_safety_deadline(rig):
    from agent_fakes import FakeLink
    from test_agent import finish, start
    from vehicle_manager.agent.request_bindings import Deadlines

    events = rig.motion.events
    rig.agent._deadlines = Deadlines(edit=1.0, map=0.5, safety_ms=20.0)
    # Production grants persistence its own bounded budget after motion revocation.
    rig.agent._cleanup_timeout_ms = 500.0

    async def save():
        events.append("map-save-start")
        await asyncio.sleep(0.08)
        events.append("map-save-durable")

    rig.agent._cleanup = save
    task = await start(rig, FakeLink(1))
    await finish(task, rig)
    assert "map-save-durable" in events
    assert next(i for i, event in enumerate(events) if event.startswith("disable:")) < events.index(
        "map-save-start"
    )
    assert events.index("map-save-durable") < events.index("exit")


async def test_deleted_map_reclaims_its_persisted_graph_files(tmp_path):
    native = NativeFixture(tmp_path / "native")
    async with Database(tmp_path / "robot.db") as database:
        points = WaypointStore(database, robot_id="r1")
        await points.prepare()
        managed = await mapping_requests(
            database,
            LocalClient(native),
            LocalClient(native),
            robot_id="r1",
            root=tmp_path / "maps",
            waypoints=points,
        )

        managed._runtime.backend.geometry_profile = admitted_profile()
        running = asyncio.create_task(managed.run())
        try:
            for _ in range(100):
                if ((await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json"))[
                    "runtime_available"
                ]:
                    break
                await asyncio.sleep(0.01)
            assert (
                (
                    await managed.map_write(
                        MapCreateRequest(
                            v=1, operation_id="create", name="temporary", expected_generation=0
                        )
                    )
                ).model_dump(mode="json")
            )["ok"]
            entry = ((await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json"))[
                "entries"
            ][0]
            directory = (
                tmp_path
                / "maps/checkpoints"
                / hashlib.sha256(entry["map_ref"]["map_id"].encode()).hexdigest()
            )
            assert list(directory.rglob("graph.posegraph"))
            assert (
                (
                    await managed.map_write(
                        MapTargetRequest(
                            v=1,
                            type="map.delete",
                            operation_id="delete",
                            map_id=entry["map_ref"]["map_id"],
                            reference_revision=entry["map_ref"]["reference_revision"],
                            expected_generation=1,
                        )
                    )
                ).model_dump(mode="json")
            )["ok"]
            assert ((await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json"))[
                "entries"
            ] == []
            assert not directory.exists()
        finally:
            running.cancel()
            await asyncio.gather(running, return_exceptions=True)
            await managed.close()


async def test_native_internal_error_is_reported_as_unavailable():
    from senior_mapping.native_session import NativeGraph

    from vehicle_core.errors import DomainError, ErrorCode

    class FailedClient:
        async def exchange(self, request):
            return IpcFailure(v=1, error="internal")

    graph = NativeGraph(FailedClient(), None)
    with pytest.raises(DomainError) as result:
        await exchange_backend(
            graph.client, BackendGateRequest(v=1, boot_id="boot", accepting=False)
        )
    assert result.value.code is ErrorCode.UNAVAILABLE


async def test_checkpoint_home_sync_does_not_overwrite_a_later_canonical_edit(tmp_path):
    from senior_mapping.references import AnchoredWaypoint, WaypointBinding
    from vehicle_manager.agent.mapping_catalog import MappingHome

    from vehicle_core.errors import DomainError, ErrorCode
    from vehicle_core.values import MapRef, Pose2D

    ref, origin = MapRef("map-home", 1), Pose2D(0.0, 0.0, 0.0)
    binding = WaypointBinding(AnchoredWaypoint("home", origin, "0", False), origin)

    class Active:
        def waypoint_bindings(self, source):
            return (binding,)

    async with Database(tmp_path / "home.db") as database:
        points = WaypointStore(database, robot_id="r1")
        await points.prepare()

        async def save(pose):
            return await points.save_home(
                waypoint_id="home",
                pose=pose,
                map_ref=ref,
                anchor_id="0",
                anchor_pose=origin,
                source_robot_id="r1",
                status="confirmed",
                adopted=True,
                latitude=None,
                longitude=None,
                expected_revision=await points.home_revision(),
            )

        await save(origin)
        coordinator = MappingHome(points, "r1")
        await coordinator(ref, "home", Active(), object(), {"0": origin}, before=True)
        edited = Pose2D(2.0, 1.0, 0.3)
        await save(edited)
        with pytest.raises(DomainError) as result:
            await coordinator(ref, "home", Active(), object(), {"0": origin}, before=False)
        assert result.value.code is ErrorCode.CONFLICT
        assert (await points.home()).waypoint.pose == edited


async def test_edited_home_is_rebased_before_binding_to_a_corrected_anchor(tmp_path):
    from senior_mapping.references import AnchoredWaypoint, WaypointBinding
    from vehicle_manager.agent.mapping_catalog import MappingHome

    from vehicle_core.values import MapRef

    ref = MapRef("corrected-home", 1)
    old_anchor = Pose2D(1.0, 1.0, 0.0)
    new_anchor = Pose2D(2.0, 1.0, math.pi / 2)
    initial = Pose2D(2.0, 1.0, 0.0)

    class Active:
        observation_sequence = 1
        changes = ()

        def waypoint_bindings(self, source):
            return (WaypointBinding(AnchoredWaypoint("home", initial, "0", False), old_anchor),)

        def update_waypoints(self, source, **fields):
            self.changes = fields["changes"]

    async with Database(tmp_path / "rebased-home.db") as database:
        points = WaypointStore(database, robot_id="r1")
        await points.prepare()

        async def save(pose):
            await points.save_home(
                waypoint_id="home",
                pose=pose,
                map_ref=ref,
                anchor_id="0",
                anchor_pose=old_anchor,
                source_robot_id="r1",
                status="confirmed",
                adopted=True,
                latitude=None,
                longitude=None,
                expected_revision=await points.home_revision(),
            )

        await save(initial)
        coordinator, active, source = MappingHome(points, "r1"), Active(), object()
        await coordinator(ref, "home", active, source, {"0": old_anchor}, before=True)
        await coordinator(ref, "home", active, source, {"0": old_anchor}, before=False)
        await save(Pose2D(3.0, 1.0, 0.0))
        await coordinator(ref, "home", active, source, {"0": new_anchor}, before=True)
        (changed,) = active.changes
        assert math.isclose(changed.waypoint.pose.x, 2.0, abs_tol=1e-8)
        assert math.isclose(changed.waypoint.pose.y, 3.0, abs_tol=1e-8)
        assert math.isclose(changed.waypoint.pose.yaw, math.pi / 2, abs_tol=1e-8)


def test_native_reference_refresh_preserves_a_fresh_pose_within_the_same_generation():
    from senior_localization.live_mapping_reference import LiveMappingReference
    from senior_mapping.navigation_bridge import NativeNavigationBridge
    from senior_mapping.workspace import WorkspaceGrid
    from test_shared_scan import install_synthetic_fixed

    from vehicle_core.values import MapRef

    node = SimpleNamespace(task_motion_allowed=lambda **_: True)
    reference = LiveMappingReference(node)
    bridge = NativeNavigationBridge(node, reference, None)
    bridge.begin("owned-boot")
    grid = WorkspaceGrid(
        MapRef("map", 1), "native-raster", 2, 2, 0.1, Pose2D(0.0, 0.0, 0.0), bytes(4)
    )
    bridge._grid = (1, grid, object())
    bridge.observe_cut(
        dict(
            boot_id="owned-boot",
            sequence=1,
            keyframe_id="0",
            anchors=[dict(id="0", x=0.0, y=0.0, yaw=0.0)],
            odom=[0.0, 0.0, 0.0],
        )
    )
    bridge._publisher = SimpleNamespace(publish=lambda message: None)
    bridge._publish_current = lambda *args: None
    fields = dict(
        active=True,
        sequence=1,
        grid_sequence=1,
        map_id="map",
        reference_revision=1,
        generation="reference-1",
    )
    install_synthetic_fixed(bridge, fields)
    stamp = SimpleNamespace(sec=1, nanosec=0)
    now = time.monotonic_ns()
    header = SimpleNamespace(
        valid=True,
        stamp=stamp,
        received_ros=stamp,
        received_steady_ns=now,
        sample_steady_ns=now,
        clock_generation=1,
        bridge_boot_id="receipt-boot",
        source_epoch="lidar-source",
        capture_generation=1,
        raw_gid="raw",
        bridge_gid="relay",
        sequence=1,
    )
    reference.observe("owned-boot", header, Pose2D(0.02, 0.0, 0.0))
    before = reference.pose_reply()
    assert before.ok
    install_synthetic_fixed(bridge, fields)
    assert reference.pose_reply() == before, "A normal map refresh revoked a still-fresh pose"
    install_synthetic_fixed(bridge, {**fields, "generation": "reference-2"})
    assert not reference.pose_reply().ok, "A corrected reference retained the old qualification"


def shared_owner(tmp_path, monkeypatch, *, profile=True):
    """Real session/store/tracker; synthetic-admitted C1 bytes, no ROS process."""
    from dataclasses import asdict

    from senior_mapping.native_session import NativeMappingBackend, NativeSession
    from test_scan_geometry import episode_frame

    from vehicle_core.values import MapRef

    native = NativeFixture(tmp_path / "wire")
    native.boot = "backend"
    native.navigation.begin(native.boot)
    native.sequence = 1
    native.anchors = [dict(id=0, x=0.0, y=0.0, yaw=0.0)]
    clock = {"now": episode_frame(1).capture.time.sample_steady_ns}
    backend = NativeMappingBackend(
        native, None, tmp_path, robot_id="test", home=None, home_id="home"
    )
    backend.geometry_profile = admitted_profile() if profile else None
    backend.clock_ns = lambda: clock["now"]
    entry = SimpleNamespace(map_ref=MapRef("test-map", 1), home_id="home", checkpoint_id=None)
    owner = NativeSession(backend, entry)
    owner.graph.boot = native.boot
    owner._configure_scan_channel(
        ScanChannelInfo(
            map_frame="map",
            odom_frame="odom",
            lidar_frame="laser",
            qualified_scan_schema=1,
            qualified_scan_path=str(tmp_path / "slot"),
            qualified_scan_nonce="nonce",
            host_boot_id="host",
        )
    )
    cut = native.cut()
    cut["capture"] = asdict(episode_frame(1).capture)
    owner._apply(GraphObservation.model_validate_json(json.dumps(cut)))
    native.navigation.observe_cut(cut)
    return owner, native, clock


async def offer_owner_scan(owner, clock, seq, *, offset=0.0, wall=True, beams=None, ingest=None):
    from dataclasses import asdict

    from senior_mapping.shared_scan import ReferenceBasis, ScanEnvelope
    from test_scan_geometry import episode_frame

    cut = owner.active.fixed_snapshot(owner.source)
    scan = episode_frame(seq, offset=offset, wall=wall)
    if beams is not None:
        from dataclasses import replace

        scan = replace(scan, beams=beams)
    clock["now"] = scan.capture.time.sample_steady_ns
    basis = ReferenceBasis(
        cut.watermark.map_ref.map_id,
        cut.watermark.map_ref.reference_revision,
        cut.watermark.reference_generation,
        cut.watermark.graph_sequence,
        cut.watermark.anchor_digest,
        str(owner._graph_cut["keyframe_id"]),
        Pose2D(0, 0, 0),
        Pose2D(0, 0, 0),
    )
    revision = (
        json.loads(owner._scan_path.read_text())["revision"] + 1 if owner._scan_path.exists() else 1
    )
    row = ScanEnvelope(
        1,
        revision,
        "valid",
        "",
        "nonce",
        "host",
        "backend",
        scan.key,
        None,
        owner._reference_floor_ns,
        basis,
        scan.valid_until_steady_ns,
        scan,
    )
    owner._scan_path.write_text(json.dumps(asdict(row)))
    owner._scan_path.chmod(0o600)
    await (owner.ingest if ingest is None else ingest)(None)
    return owner.active.fixed_snapshot(owner.source)


@pytest.mark.asyncio
async def test_shared_owner_pending_graph_consumes_independent_scan_and_motion(
    tmp_path, monkeypatch
):
    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True  # PENDING forever; no fabricated graph commits
    for seq in range(2, 5):
        cut = await offer_owner_scan(owner, clock, seq)
    assert owner.graph.sequence == 1
    assert len(cut.supports) == 2
    # A new mailbox revision can repeat the same capture; ignore it without
    # erasing independently accumulated free-space evidence.
    counts = {cell: item.count for cell, item in owner._evidence.free.cells.items()}
    assert counts
    row = json.loads(owner._scan_path.read_text())
    row["revision"] += 1
    owner._scan_path.write_text(json.dumps(row))
    await owner._consume_latest_scan()
    assert {cell: item.count for cell, item in owner._evidence.free.cells.items()} == counts
    assert owner.active.fixed_snapshot(owner.source) == cut
    original = {s.support_id for s in cut.supports}
    wall = max(cut.supports, key=lambda s: s.local_endpoints[0][1])
    for seq, offset in ((5, 0.2), (6, 0.4), (7, 0.6), (8, 0.8)):
        cut = await offer_owner_scan(owner, clock, seq, offset=offset)
    assert wall.support_id in {s.support_id for s in cut.supports}
    assert len(original & {s.support_id for s in cut.supports}) == 1
    for seq in range(9, 13):
        cut = await offer_owner_scan(owner, clock, seq, offset=0.8)
    assert len(cut.supports) == 2
    assert cut.watermark.evidence_revision > 1


async def test_initial_unbound_slot_cannot_retire_the_new_fixed_reference(tmp_path, monkeypatch):
    from senior_mapping.shared_scan import LatestScanSlot

    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    monkeypatch.setattr(native, "emit_scan", lambda: None)
    slot = LatestScanSlot(
        owner._scan_path, nonce="nonce", backend_boot="backend", host_boot_id="host"
    )
    native.navigation.slot = slot
    try:
        slot.invalidate("qualified_receipt_unavailable")
        slot.flush()
        await owner.ingest(None)
        assert not owner._fixed_retired
        assert owner._last_scan_capture is None  # Startup status never authorizes a scan.
        assert owner._installed_watermark == owner.active.fixed_snapshot(owner.source).watermark
        slot.invalidate("current_reference_input_invalid")
        slot.flush()
        await owner.ingest(None)
        assert not owner._fixed_retired
        assert owner._last_scan_capture is None
        assert owner._installed_watermark == owner.active.fixed_snapshot(owner.source).watermark
    finally:
        slot.close()


async def test_retired_unbound_slot_still_revokes_the_new_reference(tmp_path, monkeypatch):
    from senior_mapping.shared_scan import LatestScanSlot

    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    monkeypatch.setattr(native, "emit_scan", lambda: None)
    slot = LatestScanSlot(
        owner._scan_path, nonce="nonce", backend_boot="backend", host_boot_id="host"
    )
    native.navigation.slot = slot
    try:
        slot.retire()
        slot.flush()
        await owner.ingest(None)
        assert owner._fixed_retired
        assert owner._installed_watermark is None
    finally:
        slot.close()


@pytest.mark.asyncio
@pytest.mark.parametrize("reason", ["scan_decode_invalid", "expired"])
async def test_shared_owner_invalid_envelope_fences_old_file_and_recovers(
    tmp_path, monkeypatch, reason
):
    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    for sequence in range(2, 5):
        cut = await offer_owner_scan(owner, clock, sequence)
    assert cut.supports and owner._evidence.free.cells
    previous_capture = owner._last_scan_capture
    previous = owner._scan_path.read_bytes()
    row = json.loads(previous)
    row.update(
        revision=row["revision"] + 1,
        status="invalid",
        reason=reason,
        scan=None,
        key=None,
        valid_until_steady_ns=0,
    )
    invalid = json.dumps(row)
    owner._scan_path.write_text(invalid)
    await owner.ingest(None)
    assert not owner._fixed_retired and owner.localized
    assert owner._evidence.tracker._previous is None and not owner._evidence.free.cells
    assert owner.active.fixed_snapshot(owner.source) == cut
    assert owner._last_scan_capture == previous_capture
    assert owner._scan_revision == row["revision"]
    owner._scan_path.write_bytes(previous)
    await owner.ingest(None)
    assert owner._scan_revision == row["revision"]
    assert owner._evidence.tracker._previous is None
    assert owner.active.fixed_snapshot(owner.source) == cut
    owner._scan_path.write_text(invalid)
    await offer_owner_scan(owner, clock, 5)
    assert not owner._fixed_retired
    assert owner._last_scan_capture.stamp_ns > previous_capture.stamp_ns
    assert owner._evidence.tracker._previous.key.sequence == 5
    assert owner.active.fixed_snapshot(owner.source).supports == cut.supports


async def test_fresh_scan_still_commits_if_c3_preparation_crosses_live_deadline(
    tmp_path, monkeypatch
):
    from senior_mapping.runtime import MappingRuntime
    from test_scan_geometry import episode_frame

    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    runtime = MappingRuntime(None, owner.backend)
    runtime._session, runtime.phase = owner, "mapping"
    for sequence in (2, 3):
        before = await offer_owner_scan(owner, clock, sequence, ingest=runtime.ingest)
    store = owner.active._store
    prepare = store._prepare_fixed_delta
    staged_ids = []

    def expire_after_preparation(cut, delta, bounds):
        result = prepare(cut, delta, bounds)
        assert delta.key.sequence == 4
        staged_ids.extend(item.support_id for item in delta.upsert_supports)
        assert staged_ids and set(staged_ids) <= store._fixed_issued
        # The original fresh sample crosses its live deadline while C3 prepares.
        clock["now"] = episode_frame(4).valid_until_steady_ns
        return result

    monkeypatch.setattr(store, "_prepare_fixed_delta", expire_after_preparation)
    committed = await offer_owner_scan(owner, clock, 4, ingest=runtime.ingest)
    expired_row = json.loads(owner._scan_path.read_text())
    assert committed.watermark.evidence_revision > before.watermark.evidence_revision
    assert committed.watermark.evidence_key.sequence == 4
    assert committed.supports and runtime.grid() is not None
    assert runtime.phase == "mapping" and runtime.last_error is None
    assert owner.localized and not owner._fixed_retired
    assert owner._last_scan_capture == episode_frame(4).capture.time
    assert owner._scan_revision == expired_row["revision"]
    assert not store._fixed_issued
    assert owner._evidence.tracker._previous.key.sequence == 4

    monkeypatch.setattr(store, "_prepare_fixed_delta", prepare)
    # Advance the original capture, rather than rewinding the clock or renewing frame 4.
    updated = await offer_owner_scan(owner, clock, 10, ingest=runtime.ingest)
    fresh_capture = owner._last_scan_capture
    assert fresh_capture == episode_frame(10).capture.time
    assert updated.watermark.evidence_revision > committed.watermark.evidence_revision
    assert updated.watermark.evidence_key.sequence == 10
    assert runtime.phase == "mapping" and not owner._fixed_retired and runtime.grid() is not None
    # Even a new mailbox revision cannot turn the expired acquisition into new evidence.
    expired_row["revision"] = owner._scan_revision + 1
    owner._scan_path.write_text(json.dumps(expired_row))
    await runtime.ingest(None)
    assert owner.active.fixed_snapshot(owner.source) == updated
    assert owner._last_scan_capture == fresh_capture
    assert not store._fixed_issued


async def test_invalid_envelope_with_foreign_reference_still_retires(tmp_path, monkeypatch):
    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    cut = await offer_owner_scan(owner, clock, 2)
    previous = owner._scan_path.read_bytes()
    row = json.loads(previous)
    row.update(
        revision=row["revision"] + 1,
        status="invalid",
        reason="reference_changed",
        scan=None,
        key=None,
        valid_until_steady_ns=0,
    )
    row["basis"]["map_id"] = "foreign-map"
    owner._scan_path.write_text(json.dumps(row))
    await owner.ingest(None)
    assert owner._fixed_retired and not owner.localized
    owner._scan_path.write_bytes(previous)
    await owner.ingest(None)
    assert owner._fixed_retired and owner.active.fixed_snapshot(owner.source) == cut


async def test_new_scan_from_foreign_source_still_retires(tmp_path, monkeypatch):
    from test_scan_geometry import episode_frame

    from vehicle_core.errors import DomainError

    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    cut = await offer_owner_scan(owner, clock, 2)
    previous = owner._scan_path.read_bytes()
    monkeypatch.setattr(
        "test_scan_geometry.episode_frame",
        lambda sequence, **fields: episode_frame(sequence, bridge_boot="foreign-bridge", **fields),
    )
    with pytest.raises(DomainError, match="live verified cut"):
        await offer_owner_scan(owner, clock, 3)
    assert owner._fixed_retired and not owner.localized
    owner._scan_path.write_bytes(previous)
    await owner.ingest(None)
    assert owner._fixed_retired and owner.active.fixed_snapshot(owner.source) == cut


async def test_authenticated_native_ingress_failure_retires_slot_and_owner(tmp_path, monkeypatch):
    from senior_mapping.ros_runtime import RosMappingBackend
    from senior_mapping.shared_scan import LatestScanSlot

    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    cut = owner.active.fixed_snapshot(owner.source)
    monkeypatch.setattr(native, "emit_scan", lambda: None)
    slot = LatestScanSlot(
        owner._scan_path, nonce="nonce", backend_boot="backend", host_boot_id="host"
    )
    native.navigation.slot = slot
    backend = object.__new__(RosMappingBackend)
    backend._scan_accepting = True
    backend._boot = "backend"
    backend._navigation = native.navigation
    message = SimpleNamespace(
        backend_boot="backend", status=0, QUALIFIED=1, reason="ingress_failed"
    )
    try:
        # A notice without the receiving-entry authentication cannot revoke this owner.
        backend._on_qualified_scan(message, {})
        assert not native.navigation._retired
        backend._on_qualified_scan(message, {"native_receipt_authenticated": True})
        slot.flush()
        assert json.loads(owner._scan_path.read_text())["status"] == "retired"
        await owner.ingest(None)
        assert native.navigation._retired and owner._fixed_retired
        assert owner.active.fixed_snapshot(owner.source) == cut
    finally:
        slot.close()


async def test_shared_owner_occlusion_then_other_anchor_free_removes_only_wall_fragment(
    tmp_path, monkeypatch
):
    from dataclasses import asdict

    from senior_mapping.references import decode_fixed_snapshot, encode_fixed_snapshot
    from senior_mapping.shared_scan import Beam
    from test_scan_geometry import episode_frame

    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    for sequence in range(2, 5):
        cut = await offer_owner_scan(owner, clock, sequence)
    object_support = min(cut.supports, key=lambda s: s.local_endpoints[0][1])
    wall_support = max(cut.supports, key=lambda s: s.local_endpoints[0][1])
    # Missing/occluded beams never accumulate free, regardless of elapsed span.
    for sequence in range(5, 17):
        cut = await offer_owner_scan(
            owner, clock, sequence, beams=(Beam(0, (0, 0.025), None, "invalid"),)
        )
    assert cut.supports == (
        tuple(sorted((object_support, wall_support), key=lambda s: s.support_id))
    )
    native.sequence = 2
    native.anchors.append(dict(id=1, x=0.0, y=0.0, yaw=0.0))
    graph = native.cut()
    graph["capture"] = asdict(episode_frame(16).capture)
    owner._apply(GraphObservation.model_validate_json(json.dumps(graph)))
    native.navigation.observe_cut(graph)
    for sequence in range(17, 31):
        cut = await offer_owner_scan(
            owner, clock, sequence, beams=(Beam(0, (0, 0.025), (6, 0.025), "hit"),)
        )
    remaining = next(s for s in cut.supports if s.support_id == object_support.support_id)
    assert remaining.anchor_id == "0"
    assert len(remaining.local_cells) < len(object_support.local_cells)
    removed = set(object_support.local_cells) - set(remaining.local_cells)
    assert all(
        (math.floor(x / 0.05), math.floor(y / 0.05)) not in removed
        for x, y in remaining.local_endpoints
    )
    assert next(s for s in cut.supports if s.support_id == wall_support.support_id) == wall_support
    assert cut.basis.anchor_id == "1"
    assert any(tile.anchor_id == "1" for tile in cut.free_tiles)
    assert decode_fixed_snapshot(encode_fixed_snapshot(cut)) == cut


@pytest.mark.parametrize("retirement", ["source", "capture"])
async def test_production_save_keeps_independent_q_and_observed_retirement_fences_late_file(
    tmp_path, native_pair, monkeypatch, retirement
):
    import threading

    from senior_mapping import checkpoints as checkpoint_module
    from senior_mapping.shared_scan import read_latest_scan

    native, client = native_pair
    async with Database(tmp_path / "robot.db") as database:
        points = WaypointStore(database, robot_id="r1")
        await points.prepare()
        managed = await mapping_requests(
            database,
            LocalClient(client),
            LocalClient(client),
            robot_id="r1",
            root=tmp_path / "maps",
            waypoints=points,
            checkpoint_delay_s=30,
        )
        running = asyncio.create_task(managed.run())
        writer = None
        release = threading.Event()
        capture_failed = False
        try:
            for _ in range(100):
                if ((await managed.catalog(CatalogRequest(v=1))).model_dump(mode="json"))[
                    "runtime_available"
                ]:
                    break
                await asyncio.sleep(0.01)
            assert (
                (
                    await managed.map_write(
                        MapCreateRequest(
                            v=1,
                            operation_id="concurrent-save",
                            name="capture",
                            expected_generation=0,
                        )
                    )
                ).model_dump(mode="json")
            )["ok"]
            session = managed._runtime._session
            for _ in range(100):
                if session.graph.sequence == 4:
                    break
                await asyncio.sleep(0.01)
            assert session.graph.sequence == 4
            entered = threading.Event()
            original = checkpoint_module._publish_files

            def held_disk(*args):
                entered.set()
                assert release.wait(4)
                return original(*args)

            monkeypatch.setattr(checkpoint_module, "_publish_files", held_disk)
            writer = asyncio.create_task(session._save(0))
            assert await asyncio.to_thread(entered.wait, 3)
            before = session.active.fixed_snapshot(session.source)
            key = native.navigation._last_key
            # Independent source callbacks continue while the graph/fixed cut
            # is frozen and the actual durable writer is held at its disk boundary.
            for _ in range(2):
                await asyncio.sleep(0.02)
                native.emit_scan()
            assert native.navigation._last_key.sequence > key.sequence
            row = read_latest_scan(
                session._scan_path,
                0,
                nonce=session._scan_nonce,
                backend_boot=session.graph.boot,
                host_boot_id=session._host_boot_id,
            ).envelope
            assert row.scan is not None
            assert row.valid_until_steady_ns == row.scan.capture.time.sample_steady_ns + 500_000_000
            assert session.active.fixed_snapshot(session.source).watermark == before.watermark
            previous_file = session._scan_path.read_bytes()
            release.set()
            await writer
            monkeypatch.setattr(checkpoint_module, "_publish_files", original)
            if retirement == "capture":
                from vehicle_core.errors import DomainError

                durable_id = session.entry.checkpoint_id
                native.fail_capture = True
                with pytest.raises(DomainError):
                    await session._save(0)
                capture_failed = True
                assert session.entry.checkpoint_id == durable_id
            else:
                native.navigation.invalidate_current("synthetic-source-retired", retired=True)
                native.navigation.slot.flush()
            for _ in range(30):
                await session.ingest(None)
                if session._fixed_retired:
                    break
                await asyncio.sleep(0.01)
            assert session._fixed_retired and not session.localized
            after = session.active.fixed_snapshot(session.source)
            session._scan_path.write_bytes(previous_file)
            await session.ingest(None)
            assert session.active.fixed_snapshot(session.source) == after
        finally:
            release.set()
            if writer is not None:
                await asyncio.gather(writer, return_exceptions=True)
            running.cancel()
            await asyncio.gather(running, return_exceptions=True)
            if capture_failed:
                from vehicle_core.errors import DomainError

                with pytest.raises((DomainError, RuntimeError)):
                    await managed.close()
            else:
                await managed.close()


async def test_shared_owner_capacity_rejection_keeps_old_bound_supports(tmp_path, monkeypatch):
    from senior_mapping.shared_scan import Beam

    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    for sequence in range(2, 5):
        before = await offer_owner_scan(owner, clock, sequence)
    tracker = owner._evidence.tracker
    after = await offer_owner_scan(owner, clock, 5, beams=(Beam(0, (0, 0), (500, 0), "hit"),))
    assert after == before
    # This existing 500m engineering fixture is outside the deployed 20m
    # range. Store atomicity is unchanged; C2 must observe the real rejected
    # frame rather than manufacturing a sequence gap on the next complete one.
    assert owner._evidence.tracker._previous.key.sequence == 5
    assert owner._evidence.reason == "coverage_limit"
    assert not owner._fixed_retired
    assert native.reference.coverage_reason == "coverage_limit"
    identities = tracker.bound_support_ids
    for sequence in range(6, 10):
        cut = await offer_owner_scan(owner, clock, sequence)
    assert {s.support_id for s in cut.supports} == set(identities)
    assert owner._evidence.tracker.bound_support_ids == identities


async def test_shared_owner_graph_correction_overlaps_independent_wall_before_object_motion(
    tmp_path, monkeypatch
):
    from dataclasses import asdict

    from test_scan_geometry import episode_frame

    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    for sequence in range(2, 5):
        cut = await offer_owner_scan(owner, clock, sequence, wall=False)
    object_support = cut.supports[0]

    def graph_commit(sequence, sample):
        native.sequence = sequence
        graph = native.cut()
        graph["capture"] = asdict(episode_frame(sample).capture)
        owner._apply(GraphObservation.model_validate_json(json.dumps(graph)))
        native.navigation.observe_cut(graph)
        return owner.active.fixed_snapshot(owner.source)

    native.anchors.append(dict(id=1, x=0.0, y=0.0, yaw=0.0))
    graph_commit(2, 4)
    for sequence in range(5, 9):
        cut = await offer_owner_scan(owner, clock, sequence)
    wall = next(s for s in cut.supports if s.anchor_id == "1")
    native.anchors[1].update(x=-1.5, y=-1.5)
    native.anchors.append(dict(id=2, x=0.0, y=0.0, yaw=0.0))
    corrected = graph_commit(3, 8)
    raster = owner.active._store._fixed_raster
    poses = {a.anchor_id: a.pose for a in corrected.anchors}
    overlap = (
        raster.support_projection(object_support, poses["0"]).occupied
        & raster.support_projection(wall, poses["1"]).occupied
    )
    assert overlap, "independent contributions must really share cells after graph correction"
    old_x = math.floor((4.5 - corrected.grid.origin.x) / 0.05)
    old_y = math.floor((1.55 - corrected.grid.origin.y) / 0.05)
    assert corrected.grid.cells[old_y * corrected.grid.width + old_x] == 255
    for sequence in range(9, 12):
        await offer_owner_scan(owner, clock, sequence)
    for sequence, offset in ((12, 0.2), (13, 0.4), (14, 0.6), (15, 0.8)):
        cut = await offer_owner_scan(owner, clock, sequence, offset=offset)
    assert object_support.support_id not in {s.support_id for s in cut.supports}
    assert next(s for s in cut.supports if s.support_id == wall.support_id) == wall
    x0, y0, _, _ = raster.extent
    assert all(cut.grid.cells[(y - y0) * cut.grid.width + x - x0] == 100 for x, y in overlap)


def legacy_wall_consumer():
    """Admitted synthetic legacy O at (60, 0), independent of the T2 curve."""
    from senior_mapping.active import ActiveMap
    from senior_mapping.evidence import OccupancyThresholds, SourceIdentity
    from senior_mapping.fixed_evidence import FixedEvidenceConsumer
    from senior_mapping.references import AnchorPose, AnchorSnapshot, GridExtent, LegacyBase
    from senior_mapping.workspace import WorkspaceGrid, fixed_grid_id
    from test_scan_geometry import episode_frame

    from vehicle_core.values import MapRef

    ref, pose, origin = MapRef("legacy-independence", 1), Pose2D(0, 0, 0), Pose2D(0, -1, 0)
    cells = bytearray(b"\xff") * (120 * 80)
    index = 20 * 120 + 60
    cells[index] = 100
    grid = WorkspaceGrid(
        ref,
        fixed_grid_id(ref, 120, 80, 0.05, origin, bytes(cells)),
        120,
        80,
        0.05,
        origin,
        bytes(cells),
        True,
        False,
    )
    mask = bytearray((len(cells) + 7) // 8)
    mask[index // 8] |= 1 << (index % 8)
    base = LegacyBase(
        grid.grid_id,
        grid,
        "legacy-derived",
        "a" * 64,
        "synthetic-independent-legacy-wall",
        bytes(mask),
        (),
    )
    active, source, clock = ActiveMap(ref, "odom", 0.05), object(), {"now": 0}
    active.bind_verified_source(source, backend_boot="backend", source_epoch="source")
    active.commit(
        source,
        1,
        "0",
        AnchorSnapshot(
            ref,
            "odom",
            (AnchorPose("0", pose, True),),
            GridExtent(120, 80, 0, -1),
        ),
        (),
    )
    consumer = FixedEvidenceConsumer(
        OccupancyThresholds(0.05, 3, 1, 3, 1, 0.1, 1, 1, 2, -1, -5, 5, 2, 0.5),
        profile=admitted_profile(),
        clock=lambda: clock["now"],
    )
    active.bind_fixed_context(
        source,
        source_identity=SourceIdentity.from_key(episode_frame(1).key),
        host_boot_id="host",
        acceptance_floor=None,
        acceptance_floor_steady_ns=0,
        accepting=lambda: True,
        clock=lambda: clock["now"],
        profiles=consumer.profiles(),
        legacy_base=base,
    )
    return active, source, consumer, clock, index


def consume_legacy_scan(active, source, consumer, clock, scan):
    from senior_mapping.evidence import VerifiedBasis
    from senior_mapping.references import decode_fixed_snapshot, encode_fixed_snapshot

    clock["now"] = scan.capture.time.sample_steady_ns
    cut = active.fixed_snapshot(source)
    pose = Pose2D(0, 0, 0)
    basis = VerifiedBasis(
        "0",
        pose,
        pose,
        1,
        cut.watermark.anchor_digest,
        cut.watermark.map_ref,
        active.map_generation,
    )
    active.accept_scan(source, scan, basis)
    cut = consumer.consume(active, source, scan, basis)
    assert decode_fixed_snapshot(encode_fixed_snapshot(cut)) == cut
    return cut


def legacy_target(cut, index):
    grid = cut.grid
    x = int(round((3.025 - grid.origin.x) / 0.05 - 0.5))
    y = int(round((0.025 - grid.origin.y) / 0.05 - 0.5))
    return (
        bool(cut.legacy_base.live_mask[index // 8] & (1 << (index % 8))),
        grid.cells[y * grid.width + x],
    )


def test_legacy_wall_is_independent_of_overlapping_new_curve_and_its_motion():
    from test_scan_geometry import episode_frame

    active, source, consumer, clock, index = legacy_wall_consumer()
    states = []
    for seq, offset in ((2, 0), (3, 0), (4, 0), (5, 0.2), (6, 0.4), (7, 0.6), (8, 0.8)):
        cut = consume_legacy_scan(
            active, source, consumer, clock, episode_frame(seq, offset=offset, wall=False)
        )
        states.append(legacy_target(cut, index))
        assert not cut.free_tiles
        if seq == 4:
            assert len(cut.supports) == 1
        if seq == 6:
            assert not cut.supports
    # Codec round-trips above check the live bit as well as the rendered O.
    assert states == [(True, 100)] * 7


def test_restored_occupied_hit_keeps_prior_before_real_free_clears_wall():
    from dataclasses import replace

    from senior_mapping.shared_scan import Beam, ScanKey
    from test_scan_geometry import episode_frame

    from vehicle_core.sample_time import SampleTime

    active, source, consumer, clock, index = legacy_wall_consumer()
    consumer.profile = None
    beliefs, states = [], []
    for seq in range(2, 9):
        scan = episode_frame(seq, wall=False)
        ns = 10_000_000_000 + seq * 400_000_000
        capture = replace(
            scan.capture,
            time=SampleTime(
                1_700_000_000_000_000_000 + ns,
                1_700_000_000_000_000_000 + ns,
                ns,
                ns,
                1,
            ),
        )
        scan = replace(
            scan,
            key=ScanKey.of("backend", capture),
            capture=capture,
            valid_until_steady_ns=ns + 500_000_000,
            odom_base=Pose2D(0, 0, 0),
            beams=(Beam(0, (0, 0.025), (3.025 if seq == 2 else 4.025, 0.025), "hit"),),
        )
        cut = consume_legacy_scan(active, source, consumer, clock, scan)
        beliefs.append(consumer.free.cells[(60, 0)].belief)
        states.append(legacy_target(cut, index))
    assert beliefs == [5, 4, 3, 2, 1, 0, -1]
    assert states == [(True, 100)] * 6 + [(False, 0)]


async def test_shared_owner_capacity_keeps_motion_revocation_through_following_frames(
    tmp_path,
    monkeypatch,
):
    from dataclasses import replace

    from senior_mapping.references import decode_fixed_snapshot, encode_fixed_snapshot
    from senior_mapping.shared_scan import Beam
    from test_scan_geometry import episode_frame

    def stationary_frame(seq, **kw):
        scan = episode_frame(seq, **kw)
        return replace(
            scan,
            odom_base=Pose2D(0, 0, 0),
            beams=tuple(replace(b, origin_odom=(0, 0)) for b in scan.beams),
        )

    monkeypatch.setattr("test_scan_geometry.episode_frame", stationary_frame)
    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    rejected, committed = [], []
    apply = owner.active.apply_evidence

    def record_capacity(*args, **kwargs):
        from vehicle_core.errors import DomainError

        before = owner.active.fixed_snapshot(owner.source)
        delta = kwargs["delta"]
        assert delta.expected == before.watermark
        try:
            result = apply(*args, **kwargs)
        except DomainError as exc:
            if "fixed_capacity" in str(exc):
                assert owner.active.fixed_snapshot(owner.source) == before
                rejected.append(delta)
            raise
        committed.append(delta)
        return result

    monkeypatch.setattr(owner.active, "apply_evidence", record_capacity)
    object_id, wall = None, None
    states = []
    for seq in range(2, 19):
        offset = 0 if seq <= 10 else min(0.8, (seq - 10) * 0.2)
        points = [b.endpoint_odom for b in stationary_frame(seq, offset=offset, wall=True).beams]
        # 130 curve/wall hits + 39 sparse 14m background echoes; all within 20m.
        for i in range(48):
            angle = 2 * math.pi * i / 48
            if min(angle, 2 * math.pi - angle) >= 0.65:
                points.append((14 * math.cos(angle), 14 * math.sin(angle)))
        points.sort(key=lambda p: math.atan2(p[1], p[0]))
        beams = tuple(Beam(i, (0, 0), p, "hit") for i, p in enumerate(points))
        assert len(beams) == 169
        assert max(math.hypot(*p) for p in points) < 20
        cut = await offer_owner_scan(owner, clock, seq, offset=offset, beams=beams)
        if seq == 4:
            object_id = min(cut.supports, key=lambda s: s.local_endpoints[0][1]).support_id
            wall = max(cut.supports, key=lambda s: s.local_endpoints[0][1])
        if seq >= 12:
            states.append(
                (
                    seq,
                    object_id in {s.support_id for s in cut.supports},
                    object_id in owner._evidence.tracker.bound_support_ids,
                )
            )
            assert next(s for s in cut.supports if s.support_id == wall.support_id) == wall
            assert wall.support_id in owner._evidence.tracker.bound_support_ids
            if seq == 12:
                assert owner._evidence.reason == "coverage_limit"
                assert native.reference.coverage_reason == "coverage_limit"
            assert decode_fixed_snapshot(encode_fixed_snapshot(cut)) == cut
    # Missing sequence numbers no longer clear accumulated free evidence.
    # A continuing over-budget observation may reject again, but every rejected
    # full transaction must still commit its mandatory revocation-only fallback.
    assert rejected and rejected[0].key.sequence == 12
    for rejection in rejected:
        minimal = next(d for d in committed if d.key == rejection.key)
        assert minimal.expected == rejection.expected
        assert minimal.evidence_revision == rejection.evidence_revision
        assert minimal.revocations == rejection.revocations
        assert not (
            minimal.upsert_supports
            or minimal.free_tiles
            or minimal.support_cell_removals
            or minimal.legacy_edits
        )
    assert {r.support_id for r in rejected[0].revocations} == {object_id}
    fallback = next(d for d in committed if d.key.sequence == 12)
    assert fallback.expected == rejected[0].expected and fallback.key == rejected[0].key
    assert fallback.evidence_revision == rejected[0].evidence_revision
    assert fallback.revocations == rejected[0].revocations
    assert not (
        fallback.upsert_supports
        or fallback.free_tiles
        or fallback.support_cell_removals
        or fallback.legacy_edits
    )
    assert states == [(seq, False, False) for seq in range(12, 19)]
    assert owner.graph.sequence == 1 and not owner._fixed_retired


async def test_saved_restore_uses_internal_session_without_replaying_command():
    from senior_mapping.catalog import MapSelection
    from senior_mapping.runtime import MappingRuntime

    from vehicle_core.values import MapRef

    ref = MapRef("saved", 1)
    selection = MapSelection(ref, "selection-token", 7, "ready")
    entry = SimpleNamespace(map_ref=ref, checkpoint_id="complete")
    calls = []

    class Catalog:
        async def selection(self):
            return selection

        async def list(self):
            return [entry]

        async def begin_activation(self, actual, *, expected_generation):
            assert actual == ref and expected_generation == 7
            calls.append("renew-source-barrier")
            return MapSelection(ref, "new-owner-token", 8, "loading")

        async def finish_activation(self, token, *, localized):
            assert token == "new-owner-token" and localized
            calls.append("finish-source-barrier")

    class Session:
        localized = True
        entry = None

        async def activate(self):
            calls.append("activate-session")

        async def close(self):
            calls.append("close-session")

    class Backend:
        async def stopped(self):
            return True

        async def open(self, actual, *, restore):
            assert actual is entry and restore
            calls.append("open")
            session = Session()
            session.entry = entry
            return session

    runtime = MappingRuntime(Catalog(), Backend(), restore_required=True)
    await runtime.restore()
    assert calls == ["open", "renew-source-barrier", "finish-source-barrier", "activate-session"]
    assert runtime.phase == "mapping"


async def test_saved_restore_discards_session_if_selection_changes_during_open():
    from senior_mapping.catalog import MapSelection
    from senior_mapping.runtime import MappingRuntime

    from vehicle_core.values import MapRef

    ref = MapRef("saved", 1)
    selected = MapSelection(ref, "token", 7, "ready")
    entry = SimpleNamespace(map_ref=ref, checkpoint_id="complete")
    entered, release = asyncio.Event(), asyncio.Event()
    calls = []

    class Catalog:
        async def selection(self):
            return selected

        async def list(self):
            return [entry]

    class Session:
        localized = True

        async def close_failed(self):
            calls.append("fault-close")

        async def activate(self):
            calls.append("activate")

    class Backend:
        async def stopped(self):
            return True

        async def open(self, actual, *, restore):
            entered.set()
            await release.wait()
            return Session()

    runtime = MappingRuntime(Catalog(), Backend(), restore_required=True)
    restoring = asyncio.create_task(runtime.restore())
    await entered.wait()
    selected = MapSelection(MapRef("other", 1), "other", 8, "ready")
    release.set()
    await restoring
    assert calls == ["fault-close"]
    assert runtime._session is None and not runtime.recovery_pending


async def test_stale_map_command_cannot_cancel_current_restore_flight():
    from senior_contracts.wire import MapTargetBody
    from senior_mapping.catalog import MapSelection
    from senior_mapping.runtime import MappingRuntime

    from vehicle_core.errors import DomainError
    from vehicle_core.values import MapRef

    selected = MapSelection(MapRef("saved", 1), "token", 7, "ready")

    class Catalog:
        async def selection(self):
            return selected

    runtime = MappingRuntime(Catalog(), SimpleNamespace())
    hold = asyncio.Event()
    flight = asyncio.create_task(hold.wait())
    runtime._restore_task = flight
    runtime._restore_selection = selected
    try:
        with pytest.raises(DomainError, match="selection changed"):
            await runtime.execute(
                "map.activate",
                "stale",
                MapTargetBody(map_id="saved", reference_revision=1, expected_generation=6),
            )
        assert not flight.cancelled() and runtime._restore_selection == selected
    finally:
        hold.set()
        await flight


async def test_fault_checkpoint_shutdown_finishes_when_rpc_translates_cancellation():
    import senior_mapping.native_session as native

    assert hasattr(native, "_SessionCheckpointWorker")
    entered = asyncio.Event()

    async def save(sequence):
        entered.set()
        try:
            await asyncio.Event().wait()
        except asyncio.CancelledError:
            raise RuntimeError("IPC translated cancellation") from None

    worker = native._SessionCheckpointWorker(save, idle=lambda: True, max_delay_s=0.01)
    worker.changed(1)
    task = asyncio.create_task(worker.run())
    await entered.wait()
    worker.stop_without_flush()
    task.cancel()
    await asyncio.wait_for(task, 1)
    assert task.done() and worker.saved_sequence == 0


async def test_mapping_owner_shutdown_does_not_turn_cancellation_into_recovery():
    from vehicle_manager.agent.mapping_catalog import ProductionMappingRequests

    from vehicle_core.ipc import IpcError
    from vehicle_core.map_messages import BackendStopRequest

    entered = asyncio.Event()

    class Backend:
        async def stopped(self):
            return True

    class Runtime:
        phase = "idle"
        recovery_pending = False
        failed_calls = 0
        closed = False
        backend = Backend()

        def grid(self):
            return None

        async def restore(self):
            pass

        async def watch_probe(self):
            await asyncio.Future()

        async def ingest(self, observation):
            entered.set()
            try:
                await asyncio.Event().wait()
            except asyncio.CancelledError:
                raise IpcError("RPC translated cancellation") from None

        async def failed_session(self, error):
            self.failed_calls += 1
            raise AssertionError("shutdown must not start a fault recovery")

        async def close(self):
            self.closed = True

    class Endpoint:
        async def backend_stop(self, request: BackendStopRequest) -> IpcSuccess:
            return IpcSuccess(v=1)

    runtime = Runtime()
    owner = ProductionMappingRequests(Endpoint(), runtime, Endpoint(), Endpoint(), None)
    task = asyncio.create_task(owner.run())
    await entered.wait()
    task.cancel()
    result = await asyncio.wait_for(asyncio.gather(task, return_exceptions=True), 1)
    assert isinstance(result[0], asyncio.CancelledError)
    assert runtime.failed_calls == 0
    await owner.close()
    assert runtime.closed


async def test_fixed_map_install_renders_transfer_only_off_adapter_loop(tmp_path, monkeypatch):
    import hashlib
    import threading

    from senior_mapping import navigation_bridge, references
    from senior_mapping.backend_messages import BackendInstallReply, BackendInstallRequest
    from senior_mapping.ros_runtime import RosMappingBackend

    owner, native, clock = shared_owner(tmp_path, monkeypatch)
    native.pending_graph = True
    fixed = await offer_owner_scan(owner, clock, 2)
    path = tmp_path / "verified-fixed.json"
    payload = references.encode_fixed_snapshot(fixed, transfer=True)
    path.write_bytes(payload)
    path.chmod(0o600)
    tmp_path.chmod(0o700)
    real_validate = references.validate_fixed_snapshot
    adapter_thread = threading.get_ident()
    raster_checks = []

    def validate(cut, *, render=True):
        if render:
            raster_checks.append(threading.get_ident())
        return real_validate(cut, render=render)

    monkeypatch.setattr(references, "validate_fixed_snapshot", validate)
    monkeypatch.setattr(navigation_bridge, "validate_fixed_snapshot", validate)
    adapter = object.__new__(RosMappingBackend)
    adapter._lock = asyncio.Lock()
    adapter._prepare_services = lambda: None
    adapter._boot = native.boot
    adapter._navigation = native.navigation
    reply = await adapter.backend(
        BackendInstallRequest(
            v=1,
            boot_id=native.boot,
            path=str(path),
            sha256=hashlib.sha256(payload).hexdigest(),
            acceptance_floor_steady_ns=native.navigation._owner_floor_ns,
            map_id=fixed.watermark.map_ref.map_id,
            reference_revision=fixed.watermark.map_ref.reference_revision,
            generation=fixed.watermark.reference_generation,
        )
    )
    assert isinstance(reply, BackendInstallReply)
    assert reply.grid_id == fixed.grid.grid_id
    assert len(raster_checks) == 1 and raster_checks[0] != adapter_thread
