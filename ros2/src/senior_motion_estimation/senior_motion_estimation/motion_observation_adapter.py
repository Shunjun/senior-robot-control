"""Native ROS observations into the single T3 owner; no truth or drive feedback.

This adapter publishes an internal reference snapshot. Statistical model IDs are
never invented from ROS covariance. ROS/steady timestamps remain separate.
"""

import json
import math
import time
from collections import deque
from collections.abc import Callable, Hashable, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Protocol
from uuid import uuid4

from senior_perception.vision.raw_capture import capture_from_message
from senior_sensor_ingress.native_receipt import NativeReceiptInfo, ReceiptCallback

from senior_motion_estimation.estimator import Origin
from senior_motion_estimation.fusion import FusionConfig, NumericalFusion
from senior_motion_estimation.observations import (
    AdmissionConfig,
    Covariance,
    CovarianceKind,
    Frame,
    Source,
    SourceStatus,
)
from senior_motion_estimation.reference_messages import (
    ReferencePose,
    ReferenceSnapshot,
    ReferenceSource,
    SourceEpoch,
)
from senior_motion_estimation.sample_types import (
    DeltaObservation,
    MotionSample,
    PointObservation,
    physical_support,
)
from senior_motion_estimation.source_admission import AdmissionOwner
from senior_motion_estimation.source_modes import SourceMode
from senior_motion_estimation.temporal import TemporalConfig, TemporalResolver
from vehicle_core.ros_wiring import TOPICS, publisher
from vehicle_core.sample_time import SampleTime
from vehicle_core.values import Pose2D

if TYPE_CHECKING:
    from rclpy.node import Node
    from senior_motion_control.hardware_profile import HardwareMotionProfile


def publisher_gid(info: object) -> bytes:
    # //Compatible: the project's MotionExecutor retains Humble's metadata dict;
    # newer rclpy delivers a MessageInfo object instead.
    raw = (
        info.get("publisher_gid", b"")
        if isinstance(info, dict)
        else getattr(info, "publisher_gid", b"")
    )
    return bytes(raw or b"")


@dataclass(frozen=True)
class PublisherOrigin:
    sample_gid: bytes | None
    topology_gid: bytes
    basis: str
    receiver_boot: str = ""


class TimedObservationHandler(Protocol):
    def __call__(
        self,
        msg: object,
        gid: bytes | PublisherOrigin,
        now_ros: float,
        received: float,
        *,
        timing: SampleTime,
        generation: int,
        sequence: int,
    ) -> bool: ...


@dataclass(frozen=True)
class TimedHandlerBinding:
    call: TimedObservationHandler


@dataclass(frozen=True)
class LaserHandlerBinding:
    call: Callable[[object, bytes | PublisherOrigin, float, float], bool]


def observation_origin(
    info: object,
    endpoints: list[object],
    expected_name: str,
    *,
    expected_namespace: str = "/",
) -> PublisherOrigin | None:
    """Validate real metadata; never label a discovery GID as a sample GID."""
    if isinstance(info, dict) and info.get("native_receipt_authenticated") is True:
        # The inherited channel's native subscriber owns configured topology.
        # Actual message GID remains diagnostic; graph GID is unavailable here.
        return PublisherOrigin(
            publisher_gid(info) or None,
            b"",
            "native_configured_writer",
            str(info.get("receipt_boot_id", "")),
        )
    if len(endpoints) != 1:
        return None
    endpoint = endpoints[0]
    if (
        _sdk_field(endpoint, "node_name") != expected_name
        or _sdk_field(endpoint, "node_namespace") != expected_namespace
    ):
        return None
    gid_attribute = "endpoint_gid"
    return PublisherOrigin(
        publisher_gid(info) or None,
        bytes(getattr(endpoints[0], gid_attribute)),
        "configured_writer_with_optional_message_gid",
    )


def _sdk_field(message: object, name: str) -> object:
    return getattr(message, name)


def stamp_nanoseconds(stamp: object) -> int:
    seconds = _sdk_field(stamp, "sec")
    nanos = _sdk_field(stamp, "nanosec")
    if (
        not isinstance(seconds, int)
        or isinstance(seconds, bool)
        or seconds < 0
        or not isinstance(nanos, int)
        or not 0 <= nanos < 1_000_000_000
    ):
        raise ValueError("invalid native stamp")
    return seconds * 1_000_000_000 + nanos


def stamp_seconds(stamp: object) -> float:
    seconds, nanos = _sdk_field(stamp, "sec"), _sdk_field(stamp, "nanosec")
    if not isinstance(nanos, (int, float)) or not isinstance(seconds, (str, int, float)):
        raise TypeError("invalid native stamp")
    if not 0 <= nanos < 1_000_000_000:
        raise ValueError("invalid native stamp")
    return float(seconds) + float(nanos) / 1e9


SampleSink = Callable[[MotionSample, float, float, float | None, tuple[Origin, ...] | None], bool]


class NativeObservations:
    """One source admission/recovery owner. Configuration is supplied by ROS profile."""

    def __init__(
        self,
        admission: AdmissionConfig,
        temporal: TemporalConfig,
        fusion: FusionConfig,
        *,
        wheel_frame: str = "odom",
        sample_sink: SampleSink | None = None,
        source_invalidated: Callable[[Source], None] | None = None,
    ) -> None:
        # The configured odometry frame is explicit for each deployment.
        if not wheel_frame:
            raise ValueError("wheel_frame must be nonempty")
        self.wheel_frame = wheel_frame
        self.sample_sink = sample_sink
        self.source_invalidated = source_invalidated
        self.receipt_ros: float | None = None
        self.owner = AdmissionOwner(admission, event_capacity=4096) if sample_sink is None else None
        self.resolver = TemporalResolver(temporal) if sample_sink is None else None
        self.fusion = NumericalFusion(fusion) if sample_sink is None else None
        self.boot_id = uuid4().hex
        self._sequences = {source: 0 for source in Source}
        self._sequence = 0
        self._window: tuple[int, int] | None = None
        self._window_axis: int | None = None
        self.poses: deque[ReferencePose] = deque(maxlen=64)

    def invalidate_source(self, source: Source) -> None:
        if self.source_invalidated is not None:
            self.source_invalidated(source)
        if self.owner is not None:
            self.owner.interrupt_source(source)
        if source is Source.WHEEL:
            self.poses.clear()
        if source is Source.LASER:
            self._window = None
            self._window_axis = None

    def identity(
        self, source: Source, gid: bytes | PublisherOrigin, producer_epoch: str, now_ros: float
    ) -> tuple[str, int]:
        self._sequences[source] += 1
        return self.source_epoch(gid, producer_epoch), self._sequences[source]

    def source_epoch(self, gid: bytes | PublisherOrigin, producer_epoch: str) -> str:
        """Describe provenance without advancing source/sample state (diagnostics)."""
        receiver_boot = gid.receiver_boot if isinstance(gid, PublisherOrigin) else ""
        parts = producer_epoch.rsplit(":", 2)
        try:
            generation = int(parts[-2]) if len(parts) >= 2 else 1
            source_boot = (
                parts[0] if len(parts) == 3 else (producer_epoch if len(parts) == 1 else "")
            )
        except ValueError:
            generation, source_boot = 1, producer_epoch
        return json.dumps(
            SourceEpoch(
                boot_id=json.dumps([self.boot_id, receiver_boot, source_boot]),
                generation=generation,
            ).model_dump(mode="json")
        )

    def ingest(
        self,
        sample: MotionSample,
        now_ros: float,
        now_steady: float,
        *,
        origins: tuple[Origin, ...] | None = None,
    ) -> bool:
        if self.sample_sink is not None:
            return self.sample_sink(sample, now_ros, now_steady, self.receipt_ros, origins)
        assert self.owner is not None and self.resolver is not None
        decision = self.owner.ingest(sample, now_ros=now_ros, now_steady=now_steady)
        snapshot = self.owner.snapshot(
            after_cursor=self.resolver.cursor, now_ros=now_ros, now_steady=now_steady
        )
        self.resolver.consume(snapshot)
        if sample.source is Source.LASER:
            support = physical_support(sample)
            self._window = (support.start_ns, support.end_ns) if decision.accepted else None
            self._window_axis = support.end_ns if decision.accepted else None
        return decision.accepted

    # //Compatible: isolated pure callers inject one clock; ROS facades separately
    # supply handling time so queued native receipts never refresh evidence TTL.
    def wheel(
        self,
        msg: Any,
        gid: bytes | PublisherOrigin,
        now_ros: float,
        received: float,
        *,
        timing: SampleTime,
        generation: int,
        sequence: int,
        now_steady: float | None = None,
    ) -> bool:
        if msg.child_frame_id != "base_link":
            raise ValueError("wheel twist is not in body frame")
        epoch = self.source_epoch(gid, f"{generation}:{timing.clock_generation}")
        seq = sequence
        if stamp_nanoseconds(msg.header.stamp) != timing.stamp_ns:
            raise ValueError("header does not match native sample time")
        matrix = getattr(msg.twist, "covariance", None)
        covariance = (
            None
            if matrix is None
            else Covariance(
                tuple(float(matrix[i]) for i in (0, 5, 30, 35)),
                CovarianceKind.FULL,
                "standard Odometry vx/wz covariance; statistical model unverified",
                None,
            )
        )
        sample = PointObservation(
            Source.WHEEL,
            Frame.BODY,
            timing,
            epoch,
            seq,
            1.0,
            SourceStatus.VALID,
            (
                float(msg.twist.twist.linear.x),
                float(msg.twist.twist.angular.z),
            ),
            covariance,
            None,
            Pose2D(0, 0, 0),
        )
        accepted = self.ingest(sample, now_ros, received if now_steady is None else now_steady)
        if accepted and msg.header.frame_id == self.wheel_frame and hasattr(msg, "pose"):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            if (
                all(math.isfinite(x) for x in (p.x, p.y, q.x, q.y, q.z, q.w))
                and abs(q.x) < 1e-6
                and abs(q.y) < 1e-6
                and abs(q.z * q.z + q.w * q.w - 1) < 1e-6
            ):
                self.poses.append(
                    ReferencePose(
                        time=timing,
                        sequence=sample.sequence,
                        received_ros=self.receipt_ros if self.receipt_ros is not None else now_ros,
                        received_steady=received,
                        epoch=epoch,
                        x=float(p.x),
                        y=float(p.y),
                        yaw=math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z),
                    )
                )
        return accepted

    def imu(
        self,
        msg: Any,
        gid: bytes | PublisherOrigin,
        now_ros: float,
        received: float,
        *,
        timing: SampleTime,
        generation: int,
        sequence: int,
        now_steady: float | None = None,
    ) -> bool:
        # A non-body IMU must be transformed by the ROS facade before admission.
        covariance = getattr(msg, "angular_velocity_covariance", None)
        # ROS Imu explicitly marks an absent angular-velocity estimate with -1.
        # Missing covariance remains unknown, not an unavailable measurement.
        available = covariance is None or len(covariance) == 0 or covariance[0] != -1
        if available and msg.header.frame_id != "base_link":
            raise ValueError("IMU requires explicit body rotation")
        epoch = self.source_epoch(gid, f"{generation}:{timing.clock_generation}")
        seq = sequence
        if stamp_nanoseconds(msg.header.stamp) != timing.stamp_ns:
            raise ValueError("header does not match native sample time")
        uncertainty = (
            None
            if not available or covariance is None or len(covariance) != 9
            else Covariance(
                (float(covariance[8]),),
                CovarianceKind.FULL,
                "standard Imu z-rate covariance; statistical model unverified",
                None,
            )
        )
        sample = PointObservation(
            Source.IMU,
            Frame.BODY,
            timing,
            epoch,
            seq,
            1.0 if available else 0.0,
            SourceStatus.VALID if available else SourceStatus.UNAVAILABLE,
            (float(msg.angular_velocity.z) if available else 0.0,),
            uncertainty,
            None,
            Pose2D(0, 0, 0),
        )
        return self.ingest(sample, now_ros, received if now_steady is None else now_steady)

    def laser(
        self,
        msg: Any,
        gid: bytes | PublisherOrigin,
        now_ros: float,
        received: float,
        *,
        now_steady: float | None = None,
    ) -> bool:
        if not msg.valid:
            # A negative matcher result may have no usable raw endpoints.
            self.invalidate_source(Source.LASER)
            return False
        if msg.header.frame_id != "base_link":
            self.invalidate_source(Source.LASER)
            raise ValueError("scan delta is not body-frame")
        first = capture_from_message(msg.first_capture)
        second = capture_from_message(msg.second_capture)
        if (
            not first.valid
            or not second.valid
            or first.bridge_boot_id != second.bridge_boot_id
            or first.capture_generation != second.capture_generation
            or first.time.clock_generation != second.time.clock_generation
            or first.stamp_ns != stamp_nanoseconds(msg.interval_start)
            or second.stamp_ns != stamp_nanoseconds(msg.header.stamp)
        ):
            self.invalidate_source(Source.LASER)
            raise ValueError("scan interval crossed original capture lineage")
        epoch = self.source_epoch(
            gid,
            f"{second.bridge_boot_id}:{second.capture_generation}:{second.time.clock_generation}",
        )
        sample = DeltaObservation(
            Source.LASER,
            Frame.BODY,
            first.time,
            second.time,
            epoch,
            second.sequence,
            float(msg.response),
            SourceStatus.VALID,
            Pose2D(float(msg.body_delta.x), float(msg.body_delta.y), float(msg.body_delta.theta)),
            Covariance(
                tuple(float(x) for x in msg.covariance),
                CovarianceKind.FULL,
                "standard ScanMotion displacement covariance; model unverified",
                None,
            ),
            None,
            Pose2D(0, 0, 0),
        )
        from senior_motion_estimation.estimator import Origin

        origins = tuple(
            Origin(
                "laser",
                f"{h.bridge_boot_id}:{h.capture_generation}:{h.time.clock_generation}",
                h.sequence,
                h.time,
            )
            for h in (first, second)
        )
        return self.ingest(
            sample, now_ros, received if now_steady is None else now_steady, origins=origins
        )

    def snapshot(self, now_ros: float, now_steady: float) -> ReferenceSnapshot:
        assert self.owner is not None and self.resolver is not None and self.fusion is not None
        snapshot = self.owner.snapshot(
            after_cursor=self.resolver.cursor, now_ros=now_ros, now_steady=now_steady
        )
        self.resolver.consume(snapshot)
        views = dict(snapshot.sources)
        chosen = views.get(Source.LASER) or next(iter(views.values()), None)
        axis = physical_support(chosen.observation.original).end_ns if chosen else None
        b = axis if axis is not None else round(now_ros * 1e9)
        if (
            self._window is not None
            and self._window_axis is not None
            and axis is not None
            and axis >= self._window_axis
        ):
            a, b = self._window
        else:
            a = max(0, b - 100_000_000)
        result = self.fusion.update(self.resolver.resolve(a, b, snapshot), snapshot, self.resolver)
        self._sequence += 1
        return ReferenceSnapshot(
            schema_version=1,
            boot_id=self.boot_id,
            sequence=self._sequence,
            sampled_steady=now_steady,
            sampled_ros=now_ros,
            reference=result,
            poses=list(self.poses),
            sources=[
                ReferenceSource(
                    source=source.value,
                    ready=view.ready,
                    sample=view.observation.original,
                    valid_until_steady=view.observation.valid_until_steady,
                )
                for source, view in snapshot.sources
            ],
        )


def strict_reference_json(value: ReferenceSnapshot) -> str:
    """Keep the original null encoding of undefined statistics."""
    return value.model_dump_json(by_alias=True)


class NativeObservationRosBridge:
    """ROS facade attached to motion_fusion; creates no actuator publisher."""

    def __init__(
        self,
        node: "Node",
        profile: "HardwareMotionProfile",
        *,
        sample_sink: SampleSink | None = None,
        source_invalidated: Callable[[Source], None] | None = None,
        publish: bool = True,
    ) -> None:
        from nav_msgs.msg import Odometry
        from rclpy.clock import Clock, ClockType
        from senior_interfaces.msg import ScanMotion
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String

        self.node = node
        self.profile = profile
        self.core = NativeObservations(
            profile.admission(),
            profile.temporal(),
            profile.fusion(),
            wheel_frame=str(node.get_parameter("wheel_frame").value),
            sample_sink=sample_sink,
            source_invalidated=source_invalidated,
        )
        self.publisher = (
            node.create_publisher(String, TOPICS.motion_core_reference, 10) if publish else None
        )
        self._message_type = String
        self._warn_at = 0.0
        self.wheel_progress: tuple[int, float] | None = None
        self._wheel_frontier: tuple[str, int, int] | None = None
        self._subscriptions = []
        from senior_sensor_ingress.native_receipt import subscribe

        for cls, topic, logical, handler, source, writer in (
            (
                Odometry,
                profile.wheel_topic,
                "/wheel/odom",
                TimedHandlerBinding(self._wheel),
                Source.WHEEL,
                profile.wheel_publisher,
            ),
            (
                Imu,
                profile.imu_topic,
                "/imu/data",
                TimedHandlerBinding(self._imu),
                Source.IMU,
                profile.imu_publisher,
            ),
            (
                ScanMotion,
                TOPICS.motion_scan,
                TOPICS.motion_scan,
                LaserHandlerBinding(self._laser),
                Source.LASER,
                publisher("scan_motion_node").name,
            ),
        ):

            def invalidate(source: Source = source) -> None:
                self.core.invalidate_source(source)

            def expired(message: object, info: NativeReceiptInfo, source: Source = source) -> None:
                self._record_rejected_receipt(message, info, source)

            self._subscriptions.append(
                subscribe(
                    node,
                    cls,
                    topic,
                    self._typed_callback(handler, logical, topic),
                    writer=writer,
                    namespace=profile.source_namespace
                    if source is not Source.LASER
                    else publisher("scan_motion_node").namespace,
                    qos="sensor" if source is not Source.LASER else "reliable",
                    invalidate=invalidate,
                    expired=expired,
                )
            )
        self._timer = (
            node.create_timer(0.05, self._publish, clock=Clock(clock_type=ClockType.STEADY_TIME))
            if publish
            else None
        )

    def _record_rejected_receipt(
        self, message: object, info: NativeReceiptInfo, source: Source
    ) -> None:
        """Observe withdrawn transport input without parsing it into live state."""
        from senior_motion_estimation.estimator import Origin, origin_key, validate_origins
        from vehicle_core.diagnostics import process_diagnostics
        from vehicle_core.sensor_policy import default_policy

        d = process_diagnostics()
        key: Hashable = (
            "rejected_receipt",
            info.get("receipt_generation"),
            info.get("receipt_sequence"),
        )
        try:
            if source is Source.LASER:
                headers = (
                    capture_from_message(_sdk_field(message, "first_capture")),
                    capture_from_message(_sdk_field(message, "second_capture")),
                )
                roots = tuple(
                    Origin(
                        "laser",
                        f"{h.bridge_boot_id}:{h.capture_generation}:{h.time.clock_generation}",
                        int(h.sequence),
                        h.time,
                    )
                    for h in headers
                )
            else:
                from senior_sensor_ingress.native_receipt import received_sample

                sample = received_sample(info)
                roots = (
                    Origin(
                        source.value,
                        self.core.source_epoch(
                            PublisherOrigin(
                                bytes(info["publisher_gid"]),
                                bytes(info["publisher_gid"]),
                                "native_message_info_and_writer_binding",
                            ),
                            f"{info['receipt_generation']}:{sample.clock_generation}",
                        ),
                        int(info["receipt_sequence"]),
                        sample,
                    ),
                )
            validate_origins(roots)
            key = origin_key(roots)
            ages = [
                default_policy().age(
                    measured_steady=r.measurement_steady,
                    received_steady=r.received_steady,
                    now_steady=time.monotonic(),
                )
                for r in roots
            ]
            age = max(ages, key=lambda a: a.seconds)
        except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
            d.sensor_attempt(source.value, "raw", None, ("invalid_time_or_metadata",), key=key)
            d.sensor_attempt(source.value, "use", None, ("invalid_time_or_metadata",))
            return
        outcome = "expired" if age.band == "invalid" else "transport_revoked"
        d.sensor_attempt(source.value, "raw", age, (outcome,), key=key)
        d.sensor_attempt(source.value, "use", age, (outcome,))

    def _callback(
        self, handler: Callable[..., bool], topic: str, wire_topic: str
    ) -> ReceiptCallback:
        # //Compatible: old SDK registration callers supply a callable before binding its arity.
        # Production registrations above use concrete bindings and never enter this facade.
        binding = (
            LaserHandlerBinding(handler)
            if topic == TOPICS.motion_scan
            else TimedHandlerBinding(handler)
        )
        return self._typed_callback(binding, topic, wire_topic)

    def _typed_callback(
        self, handler: TimedHandlerBinding | LaserHandlerBinding, topic: str, wire_topic: str
    ) -> ReceiptCallback:
        def receive(msg: object, info: NativeReceiptInfo) -> None:

            from senior_sensor_ingress.native_receipt import received_sample, received_steady
            from tf2_ros import TransformException

            now = received_steady(info)
            expected = {
                "/wheel/odom": self.profile.wheel_publisher,
                "/imu/data": self.profile.imu_publisher,
                TOPICS.motion_scan: publisher("scan_motion_node").name,
            }
            native_checked = (
                isinstance(info, dict) and info.get("native_receipt_authenticated") is True
            )
            endpoints = (
                []
                if native_checked
                else self.node.get_publishers_info_by_topic(
                    self.node.resolve_topic_name(wire_topic)
                )
            )
            origin = observation_origin(
                info,
                endpoints,
                expected[topic],
                expected_namespace=self.profile.source_namespace
                if topic != TOPICS.motion_scan
                else publisher("scan_motion_node").namespace,
            )
            if origin is None:
                from vehicle_core.diagnostics import process_diagnostics

                role = {"/wheel/odom": "wheel", "/imu/data": "imu", TOPICS.motion_scan: "laser"}[
                    topic
                ]
                process_diagnostics().sensor_attempt(role, "raw", None, ("source_rejected",))
                if now - self._warn_at > 1:
                    self._warn_at = now
                    self.node.get_logger().warning(
                        f"native motion source rejected on {topic}: expected sole "
                        f"publisher {expected[topic]} in the configured namespace"
                    )
                return
            try:
                ros_now = self.node.get_clock().now().nanoseconds / 1e9
                if isinstance(handler, LaserHandlerBinding):
                    accepted = handler.call(msg, origin, ros_now, now)
                else:
                    sample = received_sample(info)
                    generation = int(info["receipt_generation"])
                    sequence = int(info["receipt_sequence"])
                    if topic == "/wheel/odom" and native_checked:
                        self._record_wheel_progress(
                            info["receipt_boot_id"], generation, sequence, sample.received_steady_ns
                        )
                    self.core.receipt_ros = sample.received_ros_ns / 1e9
                    accepted = handler.call(
                        msg,
                        origin,
                        ros_now,
                        now,
                        timing=sample,
                        generation=generation,
                        sequence=sequence,
                    )
                if accepted and topic == TOPICS.motion_scan:
                    self._publish(laser_update=True)
            except (
                ValueError,
                TypeError,
                AttributeError,
                OverflowError,
                TransformException,
            ) as exc:
                from vehicle_core.diagnostics import process_diagnostics
                from vehicle_core.sensor_policy import SensorClockError

                # Runtime already recorded clocks that reached its age classifier.
                # Earlier malformed payload/TF failures have counters, never age=0.
                if not isinstance(exc, SensorClockError):
                    role = {
                        "/wheel/odom": "wheel",
                        "/imu/data": "imu",
                        TOPICS.motion_scan: "laser",
                    }[topic]
                    process_diagnostics().sensor_attempt(role, "raw", None, ("invalid_data",))
                    self.core.invalidate_source(Source(role))
                if now - self._warn_at > 1:
                    self._warn_at = now
                    self.node.get_logger().warning("native motion observation unavailable")

        from senior_sensor_ingress.native_receipt import with_dds_info

        return with_dds_info(receive)

    def _record_wheel_progress(
        self, boot: str, generation: int, sequence: int, received_ns: int
    ) -> None:
        if not boot or generation <= 0 or sequence <= 0 or received_ns <= 0:
            return
        if self.wheel_progress is not None and received_ns <= self.wheel_progress[0]:
            return
        previous = self._wheel_frontier
        if previous is not None and boot == previous[0]:
            if generation < previous[1] or sequence <= previous[2]:
                return
        # Native sample sequences count incoming packets, not device clock labels.
        self._wheel_frontier = (boot, generation, sequence)
        self.wheel_progress = (received_ns, received_ns / 1e9)

    def _laser(
        self, msg: Any, gid: bytes | PublisherOrigin, now_ros: float, received: float
    ) -> bool:
        return self.core.laser(msg, gid, now_ros, received, now_steady=time.monotonic())

    def _wheel(
        self,
        msg: Any,
        gid: bytes | PublisherOrigin,
        now_ros: float,
        received: float,
        *,
        timing: SampleTime,
        generation: int,
        sequence: int,
    ) -> bool:
        # //Compatible: WHEELTEC defaults to base_footprint; the common core uses
        # base_link. Transform the actual stamped twist/pose, never relabel it.
        if msg.child_frame_id == "base_link":
            return self.core.wheel(
                msg,
                gid,
                now_ros,
                received,
                timing=timing,
                generation=generation,
                sequence=sequence,
                now_steady=time.monotonic(),
            )
        from types import SimpleNamespace as N

        from rclpy.time import Time

        from senior_motion_estimation.kinematics import compose, inverse

        transform = self.node._tf.lookup_transform(
            "base_link", msg.child_frame_id, Time.from_msg(msg.header.stamp)
        )
        q = transform.transform.rotation
        if (
            not all(math.isfinite(x) for x in (q.x, q.y, q.z, q.w))
            or abs(q.x) > 1e-6
            or abs(q.y) > 1e-6
            or abs(q.z * q.z + q.w * q.w - 1) > 1e-6
        ):
            raise ValueError("wheel body transform must be planar and normalized")
        t = transform.transform.translation
        body_from_child = Pose2D(t.x, t.y, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z))
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        c, sn = math.cos(body_from_child.yaw), math.sin(body_from_child.yaw)
        vx = c * v.x - sn * v.y + w.z * t.y
        p, rotation = msg.pose.pose.position, msg.pose.pose.orientation
        if (
            not all(math.isfinite(x) for x in (rotation.x, rotation.y, rotation.z, rotation.w))
            or abs(rotation.x) > 1e-6
            or abs(rotation.y) > 1e-6
            or abs(rotation.z * rotation.z + rotation.w * rotation.w - 1) > 1e-6
        ):
            raise ValueError("wheel pose must be planar and normalized")
        odom_child = Pose2D(
            p.x, p.y, math.atan2(2 * rotation.w * rotation.z, 1 - 2 * rotation.z * rotation.z)
        )
        odom_body = compose(odom_child, inverse(body_from_child))
        normalized = N(
            header=msg.header,
            child_frame_id="base_link",
            twist=N(
                twist=N(linear=N(x=vx), angular=N(z=w.z)),
                covariance=self._wheel_covariance(msg.twist.covariance, c, sn, t.y),
            ),
            pose=N(
                pose=N(
                    position=N(x=odom_body.x, y=odom_body.y),
                    orientation=N(
                        x=0.0, y=0.0, z=math.sin(odom_body.yaw / 2), w=math.cos(odom_body.yaw / 2)
                    ),
                )
            ),
        )
        return self.core.wheel(
            normalized,
            gid,
            now_ros,
            received,
            timing=timing,
            generation=generation,
            sequence=sequence,
            now_steady=time.monotonic(),
        )

    @staticmethod
    def _wheel_covariance(
        matrix: Sequence[float], cosine: float, sine: float, lateral_offset: float
    ) -> list[float]:
        """Project the same body-frame vx/wz Jacobian used for the measured twist."""
        rows = ((cosine, -sine, 0, 0, 0, lateral_offset), (0, 0, 0, 0, 0, 1))
        result = [0.0] * 36
        for i, target_i in enumerate((0, 5)):
            for j, target_j in enumerate((0, 5)):
                result[target_i * 6 + target_j] = sum(
                    rows[i][a] * float(matrix[a * 6 + b]) * rows[j][b]
                    for a in range(6)
                    for b in range(6)
                )
        return result

    def _imu(
        self,
        msg: Any,
        gid: bytes | PublisherOrigin,
        now_ros: float,
        received: float,
        *,
        timing: SampleTime,
        generation: int,
        sequence: int,
    ) -> bool:
        from types import SimpleNamespace

        from rclpy.time import Time

        covariance = getattr(msg, "angular_velocity_covariance", None)
        if (
            covariance is not None and len(covariance) > 0 and covariance[0] == -1
        ) or msg.header.frame_id == "base_link":
            return self.core.imu(
                msg,
                gid,
                now_ros,
                received,
                timing=timing,
                generation=generation,
                sequence=sequence,
                now_steady=time.monotonic(),
            )
        tf = self.node._tf.lookup_transform(
            "base_link", msg.header.frame_id, Time.from_msg(msg.header.stamp)
        )
        q = tf.transform.rotation
        values = (q.x, q.y, q.z, q.w)
        if not all(math.isfinite(x) for x in values) or abs(sum(x * x for x in values) - 1) > 1e-6:
            raise ValueError("IMU transform quaternion")
        v = msg.angular_velocity
        z = (
            2 * (q.x * q.z - q.y * q.w) * v.x
            + 2 * (q.y * q.z + q.x * q.w) * v.y
            + (1 - 2 * (q.x * q.x + q.y * q.y)) * v.z
        )
        row = (
            2 * (q.x * q.z - q.y * q.w),
            2 * (q.y * q.z + q.x * q.w),
            1 - 2 * (q.x * q.x + q.y * q.y),
        )
        projected = None
        if covariance is not None and len(covariance) == 9:
            projected = [0.0] * 9
            projected[8] = sum(
                row[i] * covariance[i * 3 + j] * row[j] for i in range(3) for j in range(3)
            )
        normalized = SimpleNamespace(
            header=SimpleNamespace(stamp=msg.header.stamp, frame_id="base_link"),
            angular_velocity=SimpleNamespace(z=z),
            angular_velocity_covariance=projected,
        )
        return self.core.imu(
            normalized,
            gid,
            now_ros,
            received,
            timing=timing,
            generation=generation,
            sequence=sequence,
            now_steady=time.monotonic(),
        )

    def _publish(self, *, laser_update: bool = False) -> None:
        import time

        if self.publisher is None:
            return
        value = self.core.snapshot(self.node.get_clock().now().nanoseconds / 1e9, time.monotonic())
        # The same serial owner publishes a newly usable laser window without
        # waiting for the maintenance timer. Recovery/degradation stays periodic.
        if laser_update and value.reference.mode not in {
            SourceMode.LASER_REFERENCE,
            SourceMode.FUSED_REFERENCE,
        }:
            return
        msg = self._message_type()
        msg.data = strict_reference_json(value)
        self.publisher.publish(msg)
