"""Shared v1 wire boundary and manual control ownership for one agent connection."""

import logging
import time
from collections.abc import Callable, Coroutine
from dataclasses import dataclass
from typing import Any
from uuid import uuid4

from senior_contracts.errors import ErrorCode
from senior_contracts.imu_calibration import (
    ImuCalibrationStartEnvelope,
    ImuCalibrationStatusEnvelope,
)
from senior_contracts.json_types import JsonObject
from senior_contracts.manual import ManualIntentEnvelope, RecoveryEnvelope, SimpleEnvelope
from senior_contracts.raster_binary import encode_batch
from senior_contracts.settings import (
    SettingsApplyRequest,
    SettingsGetEnvelope,
    SettingsResultEnvelope,
)
from senior_contracts.snapshot import (
    ChassisLinkStatus,
    HomePayload,
    RuntimeObservation,
    ScanLayerPayload,
    SnapshotEnvelope,
    SnapshotPayload,
    UIManualAuthority,
    VehicleDimensions,
    VehicleUI,
)
from senior_contracts.tasks import (
    NavigationGoalRequest,
    NavigationReturnHomeRequest,
    OperationQueryRequest,
    TaskExecutionEnvelope,
)
from senior_contracts.wire import (
    HEARTBEAT_WINDOW_SECONDS,
    Envelope,
    MapCatalogEnvelope,
    ResponseEnvelope,
    ResponsePayload,
    VideoCandidateEnvelope,
    VideoCloseEnvelope,
    VideoEnvelope,
    VideoSdpEnvelope,
    validate_frame,
)
from senior_contracts.workspace import MapManifestRequest

from minimal_vehicle.drive import Drive
from minimal_vehicle.driving_settings import DrivingSettings, SettingsRequest
from minimal_vehicle.mapping import MAP_COMMANDS, MapCommand, MapOperationStatus, Mapping
from minimal_vehicle.performance import Performance
from minimal_vehicle.raster import BinaryTiles
from minimal_vehicle.telemetry import Telemetry

Outbound = ResponseEnvelope | SnapshotEnvelope
Request = Envelope | VideoEnvelope
DeferredReply = Coroutine[Any, Any, list[Outbound]]
LOGGER = logging.getLogger(__name__)


class InvalidFrame(ValueError):
    """A received string failed shared v1 frame validation."""


@dataclass
class Authority:
    """Manual input source and its gesture and per-gesture sequence."""

    session_id: str
    generation: int
    identifier: str
    gesture: int = 0
    sequence: int = 0
    active: bool = False


class ControlSession:
    """Dispatch authenticated frames within one cloud-assigned epoch."""

    def __init__(
        self,
        robot_id: str,
        epoch: int,
        drive: Drive,
        *,
        telemetry: Telemetry | None = None,
        settings: DrivingSettings | None = None,
        mapping: Mapping | None = None,
        performance: Performance | None = None,
        vehicle_dimensions: VehicleDimensions | None = None,
        navigation=None,
        submit_video: Callable[[VideoEnvelope], None] | None = None,
    ) -> None:
        self._navigation = navigation
        self.robot_id = robot_id
        self.epoch = epoch
        self.drive = drive
        self._telemetry = telemetry
        self._settings = settings
        self._mapping = mapping
        self._performance = performance
        self._vehicle_dimensions = vehicle_dimensions
        self._submit_video = submit_video
        self._map_reads = mapping.open_reads(epoch) if mapping is not None else None
        self.authority: Authority | None = None
        self._generation = 0
        self._session_id: str | None = None
        self._source_sequences: dict[int, int] = {}
        self._safety_replies: dict[tuple[str, str], tuple[int | None, ResponseEnvelope]] = {}
        self._snapshot_sequence = 0
        self._snapshot_session = uuid4().hex
        self._closed = False

    def close(self) -> None:
        """Discard the current manual context on actual connection closure."""
        if not self._closed:
            self._closed = True
            if self._mapping is not None and self._map_reads is not None:
                self._mapping.close_reads(self._map_reads)
            self._release()

    def _release(self) -> None:
        self.authority = None
        if self._navigation is None or self.drive.navigation is None:
            self.drive.stop()

    def receive(self, raw: str) -> list[Outbound] | DeferredReply | bytes:
        """Process one frame and return its wire replies, if any."""
        if self._closed:
            return []
        # //Compatible: retain the shared Frame decoder and epoch, with no local expires_at check.
        try:
            request = validate_frame(raw.encode(), self.robot_id)
        except ValueError as exc:
            raise InvalidFrame("invalid agent frame") from exc
        if request.connection_epoch != self.epoch or isinstance(
            request, (ResponseEnvelope, SnapshotEnvelope)
        ):
            return []
        if self._submit_video is not None and isinstance(
            request, (VideoSdpEnvelope, VideoCandidateEnvelope, VideoCloseEnvelope)
        ):
            self._submit_video(request)
            return []
        if isinstance(request, ManualIntentEnvelope):
            self._intent(request)
            return []
        if request.type in {"safety.estop", "safety.estop.reset"}:
            return self._safety(request)
        if isinstance(request, SimpleEnvelope):
            # //Compatible: an unscoped relay release also retires this controller's raster reads.
            if (
                self._map_reads is not None
                and request.type == "control.release"
                and request.payload.authority_id is None
                and request.controller_generation is not None
            ):
                self._map_reads.disconnect(request.controller_generation)
            return [self._manual_request(request)]
        if self._settings is not None and isinstance(
            request,
            (SettingsGetEnvelope, SettingsApplyRequest, SettingsResultEnvelope),
        ):
            return self._settings_reply(self._settings, request)
        # //Compatible: retired requests have no capability and the wire schema
        # only permits an error code (no data or unsupported enum).
        if isinstance(request, (ImuCalibrationStartEnvelope, ImuCalibrationStatusEnvelope)):
            return [self._response(request, ErrorCode.UNAVAILABLE)]
        navigation = self._navigation
        if navigation is not None:
            if isinstance(request, (NavigationGoalRequest, NavigationReturnHomeRequest)):
                error = navigation.submit(request, self.authority is not None)
                return [
                    self._response(
                        request,
                        operation=ResponsePayload(
                            request_type=request.type,
                            ok=error is None,
                            error=error,
                            operation_id=request.payload.operation_id,
                            status="failed"
                            if error
                            else navigation.status(request.payload.operation_id),
                            data=navigation.query(request.payload.operation_id)
                            if error is None
                            else None,
                        ),
                    )
                ]
            if isinstance(request, TaskExecutionEnvelope):
                receipt = navigation.command(request.payload, self.authority is not None)
                from dataclasses import asdict

                return [
                    self._response(
                        request,
                        ErrorCode.CONFLICT if receipt is None else None,
                        data=asdict(receipt) if receipt else None,
                    )
                ]
            if (
                isinstance(request, OperationQueryRequest)
                and request.payload.operation_id in navigation.receipts
            ):
                error = navigation.receipts[request.payload.operation_id][1]
                view = navigation.query(request.payload.operation_id)
                return [
                    self._response(
                        request,
                        operation=ResponsePayload(
                            request_type=request.type,
                            ok=error is None,
                            error=error,
                            operation_id=request.payload.operation_id,
                            status="failed"
                            if error
                            else navigation.status(request.payload.operation_id),
                            data=view,
                        ),
                    )
                ]
        mapping = self._mapping
        if mapping is not None:
            if isinstance(request, MAP_COMMANDS + (OperationQueryRequest,)):
                return self._map_operation(mapping, request)
            if isinstance(request, MapCatalogEnvelope):
                return [
                    self._response(
                        request, data=mapping.catalog(self.robot_id).model_dump(mode="json")
                    )
                ]
            if self._map_reads is not None and isinstance(request, MapManifestRequest):
                data, error = self._map_reads.read(request, mapping.ref, mapping.raster)
                if isinstance(data, BinaryTiles):
                    response = self._response(request, data=data.manifest.model_dump(mode="json"))
                    return encode_batch(response, data.tiles, data.indices)
                return [
                    self._response(
                        request,
                        error,
                        data=data.model_dump(mode="json") if data is not None else None,
                    )
                ]
        return [self._response(request, ErrorCode.UNAVAILABLE)]

    async def _map_operation(
        self, mapping: Mapping, request: MapCommand | OperationQueryRequest
    ) -> list[Outbound]:
        operation_id = request.payload.operation_id
        status: MapOperationStatus
        if isinstance(request, OperationQueryRequest):
            status, error = await mapping.query(operation_id)
        else:
            error = await mapping.command(request)
            status = "succeeded" if error is None else "failed"
        # //Compatible: operation result fields belong to the response payload,
        # apart from request_id.
        payload = ResponsePayload(
            request_type=request.type,
            ok=error is None,
            error=error,
            operation_id=operation_id,
            status=status,
        )
        return [self._response(request, operation=payload)]

    async def _settings_reply(
        self, settings: DrivingSettings, request: SettingsRequest
    ) -> list[Outbound]:
        # //Compatible: keep the settings operation request ID distinct from the Frame request ID.
        data, error = await settings.handle(request)
        return [
            self._response(
                request, error, data=data.model_dump(mode="json") if data is not None else None
            )
        ]

    def _current_source(self, request: SimpleEnvelope | ManualIntentEnvelope) -> Authority | None:
        owner = self.authority
        if (
            owner is None
            or owner.generation != request.controller_generation
            or owner.session_id != request.session_id
        ):
            return None
        return owner

    def _record_sequence(self, request: SimpleEnvelope | ManualIntentEnvelope) -> bool:
        generation = request.controller_generation
        if generation is None or generation < self._generation:
            return False
        if request.seq <= self._source_sequences.get(generation, -1):
            return False
        self._source_sequences[generation] = request.seq
        return True

    def _intent(self, request: ManualIntentEnvelope) -> None:
        owner = self._current_source(request)
        sample = request.payload
        if (
            owner is None
            or owner.identifier != sample.authority_id
            or not self._record_sequence(request)
        ):
            return
        if sample.gesture < owner.gesture:
            return
        if sample.gesture == owner.gesture and (
            not owner.active or sample.sequence <= owner.sequence
        ):
            return

        owner.gesture = sample.gesture
        owner.sequence = sample.sequence
        owner.active = sample.linear != 0 or sample.turn != 0
        if owner.active:
            self.drive.set_input(sample.linear, sample.turn, sample.gear)
        else:
            self.drive.stop()

    def _manual_request(self, request: SimpleEnvelope) -> ResponseEnvelope:
        owner = self._current_source(request)
        generation = request.controller_generation
        identifier = request.payload.authority_id
        if generation is None:
            return self._response(request, ErrorCode.CONFLICT)

        # //Compatible: an unscoped release can come from the relay on controller socket
        # closure. The authenticated generation identifies the source in that release.
        if (
            request.type == "control.release"
            and identifier is None
            and self.authority is not None
            and self.authority.generation == generation
        ):
            if owner is not None and not self._record_sequence(request):
                return self._response(request, ErrorCode.CONFLICT)
            self._release()
            return self._response(request)

        if generation == self._generation and request.session_id != self._session_id:
            return self._response(request, ErrorCode.CONFLICT)
        if not self._record_sequence(request):
            return self._response(request, ErrorCode.CONFLICT)
        if request.type == "control.acquire":
            if self.drive.estop_latched:
                return self._response(request, ErrorCode.SAFETY_REJECTED)
            if owner is None:
                if self._navigation is not None:
                    self._navigation.stop()
                self.drive.stop()
                self._generation = generation
                self._session_id = request.session_id
                self._source_sequences = {
                    source: seq
                    for source, seq in self._source_sequences.items()
                    if source >= generation
                }
                owner = Authority(request.session_id, generation, uuid4().hex)
                self.authority = owner
            return self._response(
                request,
                data=dict(
                    authority_id=owner.identifier,
                    state="active" if owner.active else "prepared",
                ),
            )

        if owner is None or (identifier is not None and identifier != owner.identifier):
            return self._response(request, ErrorCode.CONFLICT)
        if request.type == "control.release":
            self._release()
        else:
            gesture = request.payload.gesture
            if gesture is None:
                self._release()
            elif gesture >= owner.gesture:
                owner.gesture = gesture
                owner.active = False
                self.drive.stop()
        return self._response(request)

    def _safety(self, request: SimpleEnvelope | RecoveryEnvelope) -> list[Outbound]:
        key = (request.session_id, request.request_id)
        revision = request.payload.revision if isinstance(request, RecoveryEnvelope) else None
        receipt = self._safety_replies.get(key)
        if receipt is not None:
            previous_revision, previous = receipt
            if (
                previous_revision != revision
                or previous.seq != request.seq
                or previous.payload.request_type != request.type
            ):
                return [self._response(request, ErrorCode.CONFLICT)]
            return [previous]

        if isinstance(request, SimpleEnvelope):
            if self._navigation is not None:
                self._navigation.stop("estop")
            self.drive.estop()
        elif not self.drive.reset_estop(request.payload.revision):
            response = self._response(request, ErrorCode.CONFLICT)
            self._safety_replies[key] = (revision, response)
            return [response]
        self.authority = None
        response = self._response(request)
        self._safety_replies[key] = (revision, response)
        snapshot = self.optional_snapshot()
        return [response] if snapshot is None else [response, snapshot]

    def _response(
        self,
        request: Request,
        error: ErrorCode | None = None,
        *,
        data: JsonObject | None = None,
        operation: ResponsePayload | None = None,
    ) -> ResponseEnvelope:
        # //Compatible: cloud routes replies by original request identity and source metadata.
        return ResponseEnvelope(
            v=1,
            type="response",
            robot_id=request.robot_id,
            session_id=request.session_id,
            connection_epoch=request.connection_epoch,
            request_id=request.request_id,
            seq=request.seq,
            expires_at=request.expires_at,
            controller_generation=getattr(request, "controller_generation", None),
            payload=operation
            or ResponsePayload(request_type=request.type, ok=error is None, error=error, data=data),
        )

    def has_map_scan(self) -> bool:
        observation = self._mapping.observation if self._mapping is not None else None
        return (
            observation is not None
            and observation.scan is not None
            and observation.scan.expires_at > time.monotonic()
        )

    def optional_snapshot(self) -> SnapshotEnvelope | None:
        """Build a report independently of request settlement and transport."""
        try:
            return self.snapshot()
        except Exception:
            LOGGER.warning("Vehicle snapshot construction failed")
            return None

    def snapshot(self) -> SnapshotEnvelope:
        """Describe process-local manual state and only the capabilities wired here."""
        now = time.time()
        steady = time.monotonic()
        self._snapshot_sequence += 1
        owner = self.authority
        latched = self.drive.estop_latched
        mode = "idle"
        if latched:
            mode = "estop"
        elif owner is not None and owner.active:
            mode = "manual"

        if (
            mode == "idle"
            and self._navigation is not None
            and self._navigation.state.phase in {"starting", "running"}
        ):
            mode = "task"

        # //Compatible: web status uses action and capability enums, separate from request names.
        actions = ["estop_reset"] if latched else ["acquire"]
        capabilities = ["runtime.v1", "motion.intent.v1"]
        if self._navigation is not None:
            capabilities.append("task.execution.v1")
        if self._settings is not None:
            capabilities.append("settings.v1")
        mapping = self._mapping
        raster = mapping.raster if mapping is not None else None
        if mapping is not None:
            capabilities.append("map.clear.v1")
            capabilities.append("map.home.v1")
        ref = mapping.ref if mapping is not None and raster is not None else None
        generation = mapping.generation if mapping is not None and raster is not None else None
        observation = mapping.observation if mapping is not None else None
        scan_layer, scan_points = None, []
        if observation is not None and ref is not None and generation is not None:
            scan = observation.scan
            if scan is not None and scan.expires_at > steady:
                # //Compatible: project one display sample with its original, fixed deadline.
                scan_points = scan.points
                scan_layer = ScanLayerPayload(
                    map_ref=ref,
                    map_generation=generation,
                    backend_boot=observation.source_id,
                    source_id=observation.source_id,
                    sequence=scan.sequence,
                    sampled_at=scan.sampled_at,
                    expires_at=scan.expires_at,
                    remaining_s=min(scan.expires_at - steady, scan.expires_at - scan.sampled_at),
                    hit_count=scan.hit_count,
                    preview_count=len(scan_points) // 2,
                    display_mode="preview",
                    valid=True,
                )
        ui = VehicleUI(
            schema_version=1,
            sequence=self._snapshot_sequence,
            mode=mode,
            reason="software_latched" if latched else "",
            estop_revision=self.drive.estop_revision,
            fault_revision=0,
            confirmed_estop_status="software_latched" if latched else "clear",
            body_reference=None,
            # //Compatible: the browser uses measured odometry when no body estimate is present.
            wheel_linear_mps=self._telemetry.wheel_linear_mps
            if self._telemetry is not None
            else None,
            task=self._navigation.view() if self._navigation else None,
            allowed_actions=actions,
            capabilities=capabilities,
            manual_authority=UIManualAuthority(
                authority_id=owner.identifier,
                state="active" if owner.active else "prepared",
            )
            if owner is not None
            else None,
            observation=RuntimeObservation(
                status="current",
                last_sampled_steady=steady,
                age_seconds=0.0,
            ),
        )
        # //Compatible: keep reported wheel speed available without the native telemetry asset.
        if self._telemetry is not None and self._telemetry.vehicle_telemetry is not None:
            ui.vehicle_telemetry = self._telemetry.vehicle_telemetry
        link = self.drive.chassis_link
        chassis_link: ChassisLinkStatus
        if link is None:
            chassis_link = "disabled"
        elif not link.generation:
            chassis_link = "awaiting_status"
        else:
            chassis_link = "connected" if link.connected else "disconnected"
        return SnapshotEnvelope(
            v=1,
            type="snapshot",
            robot_id=self.robot_id,
            session_id=self._snapshot_session,
            connection_epoch=self.epoch,
            request_id=uuid4().hex,
            seq=self._snapshot_sequence,
            expires_at=now + HEARTBEAT_WINDOW_SECONDS,
            payload=SnapshotPayload(
                connected=True,
                performance=self._performance.latest if self._performance is not None else None,
                localized=observation is not None,
                mapping_protocol_version=2 if mapping is not None else None,
                map_ref=ref,
                map_generation=generation,
                map_grid_id=raster.grid_id if raster is not None else None,
                home=HomePayload(
                    waypoint_id=f"{ref.map_id}:home",
                    map_ref=ref,
                    status="confirmed",
                    pose=mapping.home[0],
                )
                if mapping is not None and mapping.home[0] is not None and ref is not None
                else None,
                home_revision=mapping.home[1] if mapping is not None else 0,
                task_revision=0,
                runnable_task_ids=[],
                execution_status=self._navigation.state.phase
                if self._navigation and self._navigation.state.task_id
                else "idle",
                collected_at=now,
                navigation_ready=self._navigation.ready if self._navigation else False,
                chassis_link=chassis_link,
                chassis_paused=self._navigation.chassis_paused if self._navigation else False,
                navigation_block_reason=self._navigation.block_reason
                if self._navigation
                else getattr(mapping, "localization_block_reason", None),
                robot_pose=observation.pose if observation is not None else None,
                vehicle_dimensions=self._vehicle_dimensions,
                scan_layer=scan_layer,
                scan_points=scan_points,
                local_observations=self._telemetry.snapshot()
                if self._telemetry is not None
                else None,
                vehicle_ui=ui,
                manual_controller_generation=owner.generation if owner else None,
                manual_agent_epoch=self.epoch if owner else None,
            ),
        )
