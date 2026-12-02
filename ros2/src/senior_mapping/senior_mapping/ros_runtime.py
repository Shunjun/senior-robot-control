"""ROS/process adapter for the serial mapping owner. No database or velocity writes.

Large graph cuts use one private RAM-backed transfer file, not the bounded motion
IPC frame. Only the owner requests the next cut, so neither history nor tasks queue.
"""

import asyncio
import hashlib
import json
import os
import stat
import tempfile
import uuid
from collections.abc import Awaitable, Callable, Mapping
from pathlib import Path
from typing import TYPE_CHECKING, Literal, overload

from pydantic import TypeAdapter
from senior_contracts.json_types import JsonObject, JsonValue

from senior_mapping.backend_messages import (
    BACKEND_REQUEST,
    BackendCaptureRequest,
    BackendGateFailure,
    BackendGateReply,
    BackendGateRequest,
    BackendGridRequest,
    BackendInstallRequest,
    BackendNextRequest,
    BackendPendingReply,
    BackendReferenceRequest,
    BackendReply,
    BackendRequest,
    BackendStartReply,
    BackendStartRequest,
    BackendStatusReply,
    BackendStatusRequest,
    BackendStopRequest,
    BackendTransferReply,
    TransferReceipt,
)
from senior_mapping.messages import (
    GraphCapture,
    GraphCut,
    RasterCut,
    graph_from_sdk,
    observation_from_sdk,
    sdk_bool,
    sdk_field,
    sdk_int,
    sdk_method,
    sdk_text,
)
from senior_mapping.navigation_bridge import NativeNavigationBridge
from senior_mapping.references import FixedSnapshot, decode_fixed_snapshot
from senior_mapping.shared_scan import LatestScanSlot, decode_qualified_scan
from vehicle_core.errors import DomainError, ErrorCode
from vehicle_core.ipc_models import IpcFailure, IpcSuccess
from vehicle_core.lifecycle_events import ResourceProcesses
from vehicle_core.owned_processes import (
    OwnedCleanupBlocked,
    OwnedProcesses,
    ProcessIdentity,
    identity,
    spawn_registered,
)
from vehicle_core.process_snapshot import ProcessSnapshotReader
from vehicle_core.recovery_transport import SERVICE_RUN, RemoteResourceRegistrar
from vehicle_core.ros_wiring import TOPICS

_SDK_BOOL = TypeAdapter(bool)
_FRAMES = TypeAdapter(dict[str, str])

if TYPE_CHECKING:
    from rclpy.node import Node
    from rclpy.timer import Timer
    from senior_localization.live_mapping_reference import LiveMappingReference
    from senior_perception.learning_client import LearningClient

    from vehicle_core.config import DeviceProfile


class RosMappingBackend:
    def __init__(
        self,
        node: "Node",
        *,
        stopped: Callable[[], bool],
        reference: "LiveMappingReference | None" = None,
        contract: JsonObject | None = None,
        prepare_live: Callable[[], Awaitable[None]] | None = None,
    ) -> None:
        self.node, self._stopped = node, stopped
        self._prepare_live = prepare_live
        # //Compatible: simulator startup contracts retain their original frame identities.
        self._frames = _FRAMES.validate_python(
            (contract or {}).get(
                "mapping_frames",
                {
                    "odom_frame": "odom",
                    "base_frame": "base_link",
                    "lidar_frame": "laser_link",
                },
            )
        )
        if set(self._frames) != {"odom_frame", "base_frame", "lidar_frame"} or any(
            not isinstance(value, str) or not value or value != value.strip()
            for value in self._frames.values()
        ):
            raise ValueError("mapping startup requires explicit frame identities")
        self._services: dict[str, object] = {}
        self._child: asyncio.subprocess.Process | None = None
        self._owned: OwnedProcesses | None = None
        self._registrar = (
            RemoteResourceRegistrar("adapter") if os.environ.get(SERVICE_RUN) else None
        )
        self._owner_watch: asyncio.Task[None] | None = None
        self._resources = ResourceProcesses("mapping")
        self._boot = ""
        self._input_deadline: float | None = None
        self._root: Path | None = None
        ram = "/dev/shm" if Path("/dev/shm").is_dir() else None
        self._transfer = tempfile.TemporaryDirectory(prefix="senior-map-", dir=ram)
        self._lock = asyncio.Lock()
        self._last_request_rejection: tuple[str, str, str, str] | None = None
        self._navigation = NativeNavigationBridge(node, reference, self._call)
        self._scan_subscription: object | None = None
        self._scan_timer: Timer | None = None
        self._scan_accepting = False
        self._qualified_gid: object = None
        self._learning_client: LearningClient | None = None
        self._scan_profile: DeviceProfile
        self._scan_slot: LatestScanSlot | None = None
        self._host_boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        self._navigation.host_boot_id = self._host_boot_id
        if contract is not None:
            self._navigation.configure_contract(contract)
        self._register_qualified_receipt()

    def _prepare_services(self) -> None:
        if self._services:
            return
        try:
            from senior_interfaces.srv import (
                CaptureGraph,
                MappingGate,
                ReadGraph,
                ReadGraphCommit,
                ReadMappingGrid,
                ReadMappingPose,
            )
        except ImportError as exc:
            # //Compatible: older ROS installs have no mapping gate; preserve existing control.
            raise DomainError(
                ErrorCode.UNAVAILABLE, "mapping interfaces need a coordinated rebuild"
            ) from exc

        self._services = {
            "grid": self.node.create_client(ReadMappingGrid, TOPICS.senior_slam_read_mapping_grid),
            # //Compatible: retained diagnostic service; no production freshness polling.
            "pose": self.node.create_client(ReadMappingPose, TOPICS.senior_slam_read_mapping_pose),
            "graph": self.node.create_client(ReadGraph, TOPICS.senior_slam_read_graph),
            "next": self.node.create_client(ReadGraphCommit, TOPICS.senior_slam_read_graph_commit),
            "capture": self.node.create_client(CaptureGraph, TOPICS.senior_slam_capture_graph),
            "gate": self.node.create_client(MappingGate, TOPICS.senior_slam_mapping_gate),
        }

    @overload
    async def _call(self, method: Literal["graph", "capture"]) -> object: ...
    @overload
    async def _call(self, method: Literal["pose"], *, boot_id: str) -> object: ...
    @overload
    async def _call(self, method: Literal["gate"], *, boot_id: str, accepting: bool) -> object: ...
    @overload
    async def _call(
        self, method: Literal["grid", "next"], *, boot_id: str, graph_commit_sequence: int
    ) -> object: ...

    async def _call(
        self,
        method: Literal["graph", "capture", "pose", "gate", "grid", "next"],
        *,
        boot_id: str | None = None,
        accepting: bool | None = None,
        graph_commit_sequence: int | None = None,
    ) -> object:
        # Use the original generated IDL classes and explicit fields, never dynamic setattr.
        from senior_interfaces.srv import (
            CaptureGraph,
            MappingGate,
            ReadGraph,
            ReadGraphCommit,
            ReadMappingGrid,
            ReadMappingPose,
        )

        request: object
        if method == "gate":
            assert boot_id is not None and accepting is not None
            gate = MappingGate.Request()
            gate.boot_id = boot_id
            gate.accepting = accepting
            request = gate
        elif method == "grid":
            assert boot_id is not None and graph_commit_sequence is not None
            grid = ReadMappingGrid.Request()
            grid.boot_id = boot_id
            grid.graph_commit_sequence = graph_commit_sequence
            request = grid
        elif method == "next":
            assert boot_id is not None and graph_commit_sequence is not None
            next_cut = ReadGraphCommit.Request()
            next_cut.boot_id = boot_id
            next_cut.graph_commit_sequence = graph_commit_sequence
            request = next_cut
        elif method == "pose":
            assert boot_id is not None
            pose = ReadMappingPose.Request()
            pose.boot_id = boot_id
            request = pose
        elif method == "capture":
            request = CaptureGraph.Request()
        else:
            request = ReadGraph.Request()
        client = self._services[method]
        deadline = asyncio.get_running_loop().time() + 10
        while not _SDK_BOOL.validate_python(sdk_method(client, "service_is_ready"), strict=True):
            if self._child is None or self._child.returncode is not None:
                raise DomainError(ErrorCode.UNAVAILABLE, "SLAM process is not running")
            if asyncio.get_running_loop().time() >= deadline:
                raise DomainError(ErrorCode.TIMEOUT, "SLAM service did not start")
            await asyncio.sleep(0.02)
        future = sdk_method(client, "call_async", request)
        try:
            while not _SDK_BOOL.validate_python(sdk_method(future, "done"), strict=True):
                if asyncio.get_running_loop().time() >= deadline:
                    raise DomainError(ErrorCode.TIMEOUT, "SLAM service timed out")
                await asyncio.sleep(0.005)
            response = sdk_method(future, "result")
            if response is None:
                raise DomainError(ErrorCode.UNAVAILABLE, "SLAM returned no response")
            return response
        finally:
            if not _SDK_BOOL.validate_python(sdk_method(future, "done"), strict=True):
                sdk_method(future, "cancel")

    def _log_request_rejection(self, method: str, error: Exception, code: ErrorCode) -> None:
        signature = method, type(error).__name__, code.value, str(error)
        if signature == self._last_request_rejection:
            return
        self._last_request_rejection = signature
        self.node.get_logger().error(
            f"mapping_backend_request_rejected method={method} error_type={signature[1]} "
            f"error_code={code.value} detail={signature[3]}"
        )

    async def backend(self, request: BackendRequest) -> BackendReply:
        async with self._lock:
            method = "unknown"
            rejected = False
            try:
                method = request.type.removeprefix("map.backend.")
                if not isinstance(request, BackendStopRequest):
                    self._prepare_services()
                if isinstance(request, BackendStatusRequest):
                    return BackendStatusReply(v=1, stopped=bool(self._stopped()))
                if isinstance(request, BackendStartRequest):
                    if self._child is not None or not self._stopped():
                        raise DomainError(
                            ErrorCode.CONFLICT, "vehicle must stop before live handoff"
                        )
                    if self._prepare_live is not None:
                        try:
                            await self._prepare_live()
                        except (RuntimeError, OSError) as exc:
                            self.node.get_logger().error(str(exc))
                            raise DomainError(ErrorCode.UNAVAILABLE, str(exc)) from exc
                    return await self._start(request)
                if isinstance(request, BackendStopRequest):
                    if "boot_id" in request.model_fields_set and request.boot_id != self._boot:
                        raise DomainError(ErrorCode.CONFLICT, "SLAM stop boot changed")
                    await self._stop()
                    return IpcSuccess(v=1)
                if request.boot_id != self._boot or not self._boot:
                    raise DomainError(ErrorCode.CONFLICT, "SLAM boot changed")
                if isinstance(request, BackendGateRequest):
                    response = await self._call(
                        "gate", boot_id=self._boot, accepting=request.accepting
                    )
                    if (
                        sdk_bool(response, "ok")
                        and request.accepting
                        and sdk_int(response, "graph_commit_sequence") == 0
                    ):
                        await self._wait_initial_commit()
                    return (
                        BackendGateReply(v=1, sequence=sdk_int(response, "graph_commit_sequence"))
                        if sdk_bool(response, "ok")
                        else BackendGateFailure(
                            v=1, sequence=sdk_int(response, "graph_commit_sequence")
                        )
                    )
                if isinstance(request, BackendGridRequest):
                    if request.purpose not in ("diagnostic", "migrate_legacy"):
                        raise DomainError(ErrorCode.CONFLICT, "raw raster is localization-only")
                    if request.purpose == "migrate_legacy":
                        if getattr(self, "_legacy_raster_used", False):
                            raise DomainError(ErrorCode.CONFLICT, "legacy raster already consumed")
                        self._legacy_raster_used = True
                    cut = await self._navigation.raster(request.sequence)
                    if isinstance(cut, BackendPendingReply):
                        return cut
                    return self._versioned_transfer(await self._transfer_cut(cut))
                if isinstance(request, BackendReferenceRequest):
                    if request.active is False:
                        self._navigation.withdraw()
                    else:
                        self._navigation.authorize(request)
                    return IpcSuccess(v=1)
                if isinstance(request, BackendInstallRequest):
                    fixed_cut = await asyncio.to_thread(
                        _read_fixed_transfer, request.path, request.sha256
                    )
                    if request.acceptance_floor_steady_ns != self._navigation._owner_floor_ns:
                        raise DomainError(ErrorCode.CONFLICT, "fixed reference floor changed")
                    # The transfer decoder already re-rendered the immutable cut.
                    ack = self._navigation.install_fixed(
                        fixed_cut,
                        graph_cut=self._navigation._cut,
                        raster_already_validated=True,
                    )
                    if request.coverage_reason == "coverage_limit":
                        self._navigation.authorize(
                            BackendReferenceRequest(
                                v=1,
                                boot_id=request.boot_id,
                                active=True,
                                sequence=fixed_cut.watermark.graph_sequence,
                                map_id=request.map_id,
                                reference_revision=request.reference_revision,
                                generation=request.generation,
                                acceptance_floor_steady_ns=request.acceptance_floor_steady_ns,
                                coverage_reason=request.coverage_reason,
                            )
                        )
                    return ack
                if isinstance(request, BackendNextRequest):
                    response = await self._call(
                        "next", boot_id=self._boot, graph_commit_sequence=request.sequence
                    )
                    if sdk_int(response, "status") == sdk_int(response, "PENDING"):
                        return BackendPendingReply(v=1)
                    if sdk_int(response, "status") != sdk_int(response, "OK"):
                        raise DomainError(ErrorCode.CONFLICT, "SLAM commit history is unavailable")
                    return await self._publish_cut(response)
                if isinstance(request, BackendCaptureRequest):
                    response = await self._call("capture")
                    if (
                        sdk_int(response, "status") != sdk_int(response, "OK")
                        or sdk_text(response, "boot_id") != self._boot
                    ):
                        raise DomainError(
                            ErrorCode.OPERATION_UNKNOWN, "SLAM capture was not confirmed"
                        )
                    graph = self._graph(response)
                    if self._root is None:
                        raise DomainError(ErrorCode.UNAVAILABLE, "capture root unavailable")
                    capture_cut = GraphCapture(
                        boot_id=graph.boot_id,
                        sequence=graph.sequence,
                        odom_frame=graph.odom_frame,
                        map_frame=graph.map_frame,
                        anchors=graph.anchors,
                        prefix=str(self._root / sdk_text(response, "relative_prefix")),
                        pair_digest=sdk_text(response, "pair_digest"),
                    )
                    return self._versioned_transfer(await self._transfer_cut(capture_cut))
                raise DomainError(ErrorCode.VALIDATION, "unknown mapping backend request")
            except DomainError as exc:
                rejected = True
                self._log_request_rejection(method, exc, exc.code)
                return IpcFailure(v=1, error=exc.code.value)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                rejected = True
                self._log_request_rejection(method, exc, ErrorCode.VALIDATION)
                return IpcFailure(v=1, error=ErrorCode.VALIDATION.value)
            finally:
                if not rejected:
                    self._last_request_rejection = None

    async def _wait_initial_commit(self) -> None:
        """Wait for a qualified first cut within the original start deadline.

        An owned EMPTY watermark is not a scan witness. Native status and input
        qualification remain authoritative; no UNAVAILABLE cut is consumed.
        """
        deadline = self._input_deadline
        if deadline is None:
            raise DomainError(ErrorCode.CONFLICT, "SLAM input deadline is unavailable")
        loop = asyncio.get_running_loop()
        while (remaining := deadline - loop.time()) > 0:
            try:
                graph = await asyncio.wait_for(self._call("graph"), remaining)
            except asyncio.TimeoutError:
                break
            if (
                sdk_text(graph, "boot_id") != self._boot
                or sdk_text(graph, "odom_frame") != self._frames["odom_frame"]
                or sdk_text(graph, "map_frame") != "map"
            ):
                raise DomainError(ErrorCode.CONFLICT, "SLAM boot changed")
            if loop.time() >= deadline:
                break
            if (
                sdk_int(graph, "status") == sdk_int(graph, "OK")
                and sdk_bool(graph, "graph_commit_watermark_valid")
                and sdk_int(graph, "graph_commit_sequence") > 0
                and sdk_bool(graph, "last_committed_scan_valid")
            ):
                return
            await asyncio.sleep(min(0.02, max(0.0, deadline - loop.time())))
        raise DomainError(ErrorCode.UNAVAILABLE, "SLAM input did not become ready")

    async def _start(self, request: BackendStartRequest) -> BackendStartReply:
        from ament_index_python.packages import get_package_prefix, get_package_share_directory

        if self._child is not None:
            raise DomainError(ErrorCode.CONFLICT, "old SLAM must exit before starting another")
        if not self._stopped():
            raise DomainError(ErrorCode.CONFLICT, "vehicle must stop before changing maps")
        if any(
            value is not None and value != self._frames[key]
            for key, value in (
                ("odom_frame", request.odom_frame),
                ("base_frame", request.base_frame),
                ("lidar_frame", request.lidar_frame),
            )
        ):
            raise DomainError(ErrorCode.CONFLICT, "mapping startup frame identity changed")
        root = Path(request.capture_root)
        if not root.is_absolute() or root.is_symlink() or root.resolve() != root:
            raise DomainError(ErrorCode.VALIDATION, "capture root must be canonical")
        root.mkdir(mode=0o700, parents=True, exist_ok=True)
        if root.stat().st_uid != os.getuid() or root.stat().st_mode & 0o077:
            raise DomainError(ErrorCode.VALIDATION, "capture root must be private")
        executable = (
            Path(get_package_prefix("senior_mapping")) / "lib/senior_mapping/slam_graph_node"
        )
        config = Path(get_package_share_directory("senior_mapping")) / "config/slam.yaml"
        expected_boot = str(uuid.uuid4())
        parameters = {
            "production_boot_id": expected_boot,
            "production_session": True,
            "capture_directory": str(root),
            "bounded_scan_topic": TOPICS.safety_raw_scan,
            "use_map_saver": False,
            "enable_interactive_mode": False,
            "transform_publish_period": 0.0,
            **self._frames,
            "use_sim_time": bool(self.node.get_parameter("use_sim_time").value),
        }
        if request.prefix:
            parameters.update(
                production_graph_prefix=request.prefix,
                production_graph_digest=request.pair_digest,
                production_seed=request.seed,
            )
        args = [
            str(executable),
            "--ros-args",
            "--params-file",
            str(config),
            "-r",
            "/map:=/senior/slam/unqualified_map",
            "-r",
            "/map_metadata:=/senior/slam/unqualified_metadata",
        ]
        for key, value in parameters.items():
            args.extend(["-p", f"{key}:={json.dumps(value)}"])
        environment = {**os.environ, "OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1"}
        service_run = os.environ.get(SERVICE_RUN)
        tree: OwnedProcesses | None = None

        def bind_owner(proof: ProcessIdentity) -> None:
            nonlocal tree
            tree = OwnedProcesses(
                proof,
                run_id=service_run or expected_boot,
                lease="mapping_runtime",
                source=ProcessSnapshotReader.from_environment(service_run) if service_run else None,
            )

        if self._registrar is not None:
            self._child = await spawn_registered(
                args,
                environment,
                module="adapter",
                registrar=self._registrar,
                on_registered=bind_owner,
            )
        else:
            # //Compatible: isolated standalone ROS has no service recovery capability.
            self._child = await asyncio.create_subprocess_exec(
                *args, env=environment, start_new_session=True
            )
        if tree is None:
            bind_owner(identity(self._child.pid))
        assert tree is not None
        self._owned, child = tree, self._child

        async def watch_owned() -> None:
            while child.returncode is None:
                if tree.source is None:
                    # //Compatible: standalone discovery can scan the whole process table.
                    await asyncio.to_thread(tree.discover)
                else:
                    tree.discover()
                await asyncio.sleep(0.1)

        self._owner_watch = asyncio.create_task(watch_owned())
        self._resources.started(self._child.pid)
        self._root = root
        self._legacy_raster_used = False
        try:
            deadline = asyncio.get_running_loop().time() + 10
            self._input_deadline = deadline
            while True:
                graph = await self._call("graph")
                if sdk_bool(graph, "graph_commit_watermark_valid"):
                    break
                if asyncio.get_running_loop().time() >= deadline:
                    raise DomainError(ErrorCode.UNAVAILABLE, "SLAM input did not become ready")
                await asyncio.sleep(0.02)
            if (
                sdk_text(graph, "boot_id") != expected_boot
                or sdk_text(graph, "boot_id") == self._boot
                or sdk_text(graph, "odom_frame") != self._frames["odom_frame"]
                or sdk_text(graph, "map_frame") != "map"
                or not sdk_bool(graph, "graph_commit_watermark_valid")
            ):
                raise DomainError(ErrorCode.CONFLICT, "SLAM did not start a fresh owned graph")
            self._boot = sdk_text(graph, "boot_id")
            self._navigation.begin(self._boot, sdk_text(graph, "odom_frame"))
            self._start_scan_channel()
            assert self._scan_slot is not None
            return BackendStartReply(
                v=1,
                boot_id=self._boot,
                odom_frame=sdk_text(graph, "odom_frame"),
                lidar_frame=self._frames["lidar_frame"],
                map_frame=sdk_text(graph, "map_frame"),
                loaded=await self._transfer_cut(self._graph(graph)),
                qualified_scan_path=str(self._scan_slot.path),
                qualified_scan_nonce=self._scan_slot.nonce,
                qualified_scan_schema=1,
                host_boot_id=self._host_boot_id,
            )
        except BaseException:
            await self._stop()
            raise

    def _register_qualified_receipt(self) -> None:
        # //Compatible: Humble rclpy has no per-message GID. Reuse the node's
        # original authenticated native receipt group, registered before first spin.
        try:
            from senior_interfaces.msg import QualifiedMappingScan
        except ImportError:
            # //Compatible: older installs keep control available, but cannot start mapping.
            return
        from senior_sensor_ingress.native_receipt import subscribe

        self._scan_subscription = subscribe(
            self.node,
            QualifiedMappingScan,
            TOPICS.senior_slam_qualified_scan,
            self._on_qualified_scan,
            writer="slam_toolbox",
            qos="reliable",
            invalidate=self._invalidate_qualified,
        )

    def _invalidate_qualified(self) -> None:
        if self._scan_accepting:
            self._navigation.invalidate_current("qualified_receipt_unavailable")

    def _start_scan_channel(self) -> None:
        from senior_perception.learning_client import LearningClient

        from vehicle_core.config import DeviceProfile

        if self._scan_subscription is None:
            raise DomainError(ErrorCode.UNAVAILABLE, "qualified scan interfaces need a rebuild")
        self._scan_profile = DeviceProfile()
        claim = os.environ.get("SENIOR_STARTUP_LEARNING_CLAIM")
        if claim:
            self._learning_client = LearningClient(Path(claim), read_only=True)
        self._scan_slot = LatestScanSlot(
            Path(self._transfer.name) / "latest-scan.json",
            nonce=str(uuid.uuid4()),
            backend_boot=self._boot,
            host_boot_id=self._host_boot_id,
        )
        self._navigation.slot = self._scan_slot
        self._qualified_gid = None
        self._scan_accepting = True
        self._scan_timer = self.node.create_timer(0.05, self._poll_scan_channel)

    def _on_qualified_scan(self, message: object, info: object) -> None:
        if not self._scan_accepting or sdk_text(message, "backend_boot") != self._boot:
            return
        # The native receiving entry already checked configured writer/type/namespace.
        if not isinstance(info, dict) or info.get("native_receipt_authenticated") is not True:
            return
        metadata: Mapping[str, object] = info
        self._qualified_gid = metadata.get("publisher_gid")  # Diagnostic only.
        if sdk_int(message, "status") != sdk_int(message, "QUALIFIED"):
            self._navigation.invalidate_current(
                sdk_text(message, "reason") or "native_invalid",
                retired=sdk_text(message, "reason") == "ingress_failed",
            )
            return
        if (
            sdk_text(sdk_field(sdk_field(message, "scan"), "capture"), "frame_id")
            != self._frames["lidar_frame"]
        ):
            self._navigation.invalidate_current("scan_frame_changed")
            return
        try:
            view = None if self._learning_client is None else self._learning_client.view
            scan = decode_qualified_scan(
                message, self._scan_profile, learning_view=view, host_boot_id=self._host_boot_id
            )
            self._navigation.observe_scan(scan, sdk_field(sdk_field(message, "scan"), "capture"))
        except ValueError:
            self._navigation.invalidate_current("scan_decode_invalid")

    def _poll_scan_channel(self) -> None:
        if not self._scan_accepting:
            return
        if self._learning_client is not None:
            self._learning_client.poll()
        # Receiving-entry loss is delivered by _invalidate_qualified; do not
        # repeat graph qualification in this forwarding/housekeeping layer.
        self._navigation.check_current()
        self._navigation.poll_contract()
        if self._scan_slot is not None and self._scan_slot.error is not None:
            if self._navigation.reference is not None:
                self._navigation.reference.set_current_coverage(False, "scan_slot_unavailable")

    async def _stop(self) -> None:
        self._scan_accepting = False
        self._navigation.withdraw()
        # The shared receipt group belongs to the node and is closed by its context;
        # the accepting fence above disables only this mapping session's input.
        if self._scan_timer is not None:
            self.node.destroy_timer(self._scan_timer)
            self._scan_timer = None
        if self._learning_client is not None:
            self._learning_client.close()
            self._learning_client = None
        if self._scan_slot is not None:
            await asyncio.to_thread(self._scan_slot.close)
            self._scan_slot = self._navigation.slot = None
        if self._owner_watch is not None:
            self._owner_watch.cancel()
            await asyncio.gather(self._owner_watch, return_exceptions=True)
            self._owner_watch = None
        if self._owned is not None:
            await self._owned.stop()
        if self._child is not None and self._owned is None:
            raise OwnedCleanupBlocked("SLAM owner cleanup unproven")
        if self._child is not None:
            await self._child.wait()
            self._resources.exited(self._child.pid)
            if self._registrar is not None:
                await asyncio.to_thread(self._registrar.release_resources, "adapter")
        self._child = None
        self._owned = None
        self._input_deadline = None

    @staticmethod
    def _graph(response: object) -> GraphCut:
        return graph_from_sdk(response)

    async def _publish_cut(self, response: object) -> BackendTransferReply:
        # Retain the old unavailable error for an unverified scan geometry.
        from senior_mapping.messages import sdk_int

        if sdk_int(response, "raw_ray_angle_sign") not in (-1, 1):
            raise DomainError(ErrorCode.UNAVAILABLE, "SLAM scan geometry is unavailable")
        cut = observation_from_sdk(response)
        if (
            cut.boot_id != self._boot
            or cut.odom_frame != self._frames["odom_frame"]
            or cut.map_frame != "map"
            or cut.capture.frame_id != self._frames["lidar_frame"]
        ):
            raise DomainError(ErrorCode.CONFLICT, "SLAM observation frame identity changed")
        self._navigation.observe(cut)
        return self._versioned_transfer(await self._transfer_cut(cut))

    async def _transfer_cut(self, cut: GraphCut | RasterCut) -> TransferReceipt:
        path = Path(self._transfer.name) / "cut.json"

        def write() -> str:
            payload = json.dumps(
                cut.model_dump(mode="json"), allow_nan=False, separators=(",", ":")
            ).encode()
            if len(payload) > 8 * 1024 * 1024:
                raise DomainError(ErrorCode.UNAVAILABLE, "mapping cut exceeds transfer budget")
            path.write_bytes(payload)
            path.chmod(0o600)
            return hashlib.sha256(payload).hexdigest()

        digest = await asyncio.to_thread(write)
        return TransferReceipt(path=str(path), sha256=digest)

    @staticmethod
    def _versioned_transfer(receipt: TransferReceipt) -> BackendTransferReply:
        return BackendTransferReply(v=1, path=receipt.path, sha256=receipt.sha256)

    async def request(self, kind: str, **fields: JsonValue) -> dict[str, object]:
        # //Compatible: older test/external adapters enter through the same request decoder.
        request = BACKEND_REQUEST.validate_python({"v": 1, "type": kind, **fields}, extra="ignore")
        return (await self.backend(request)).model_dump(mode="json", exclude={"v"})

    async def close(self) -> None:
        await self._stop()
        if self._registrar is not None:
            self._registrar.close()
        self._transfer.cleanup()
        self._navigation.close()
        for client in self._services.values():
            sdk_method(self.node, "destroy_client", client)


def _read_fixed_transfer(path_text: str, digest: str) -> FixedSnapshot:
    path = Path(path_text)
    if not path.is_absolute() or ".." in path.parts:
        raise DomainError(ErrorCode.VALIDATION, "fixed transfer path must be canonical")
    directory_fd = os.open("/", os.O_RDONLY | os.O_DIRECTORY)
    try:
        # Pin each ancestor inode without following symlinks, including races.
        for part in path.parts[1:-1]:
            parent = os.open(
                part, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=directory_fd
            )
            os.close(directory_fd)
            directory_fd = parent
        directory = os.fstat(directory_fd)
        if directory.st_uid != os.getuid() or directory.st_mode & 0o077:
            raise DomainError(ErrorCode.VALIDATION, "fixed transfer directory must be private")
        fd = os.open(path.name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=directory_fd)
    finally:
        os.close(directory_fd)
    with os.fdopen(fd, "rb") as stream:
        metadata = os.fstat(stream.fileno())
        if (
            not stat.S_ISREG(metadata.st_mode)
            or metadata.st_uid != os.getuid()
            or metadata.st_mode & 0o077
            or metadata.st_size > 8 * 1024 * 1024
        ):
            raise DomainError(ErrorCode.VALIDATION, "fixed transfer must be private and bounded")
        payload = stream.read(8 * 1024 * 1024 + 1)
    if len(payload) > 8 * 1024 * 1024 or hashlib.sha256(payload).hexdigest() != digest:
        raise DomainError(ErrorCode.CONFLICT, "fixed transfer digest changed")
    try:
        return decode_fixed_snapshot(payload, transfer=True)
    except (ValueError, TypeError) as exc:
        raise DomainError(ErrorCode.VALIDATION, "fixed transfer is invalid") from exc
