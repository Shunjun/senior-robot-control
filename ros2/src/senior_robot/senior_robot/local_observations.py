"""Read-only native display observations. No map, TF or motion admission dependencies."""

import math
import time
from hashlib import sha256
from typing import Any, TypedDict

from pydantic import ValidationError
from senior_contracts.snapshot import (
    LocalLidar,
    LocalObservations,
    LocalOdometry,
    RobotPosePayload,
    ScanPointPayload,
)
from senior_sensor_ingress.native_receipt import NativeReceiptInfo, received_sample

from vehicle_core.ros_wiring import TOPICS, publisher
from vehicle_core.sample_time import SampleTime
from vehicle_core.sensor_policy import default_policy
from vehicle_core.source_order import SourceOrder


class LocalObservationInput:
    def __init__(self) -> None:
        self._wheel_order = SourceOrder()
        self._scan_order = SourceOrder()
        self._odometry: LocalOdometry | None = None
        self._lidar: LocalLidar | None = None
        self._scan_frontier: tuple[str, int, int] | None = None

    def invalidate_wheel(self) -> None:
        self._odometry = None

    def invalidate_scan(self) -> None:
        self._lidar = None

    def current(self, now_ns: int | None = None) -> LocalObservations | None:
        now = time.monotonic_ns() if now_ns is None else now_ns
        return LocalObservations(odometry=self._odometry, lidar=self._lidar).at(now / 1e9)

    def wheel(self, message: Any, info: NativeReceiptInfo) -> None:
        if not info["native_receipt_authenticated"] or not info["publisher_gid"]:
            return
        try:
            timing = received_sample(info)
            boot = info["receipt_boot_id"]
            generation = info["receipt_generation"]
            gid = info["publisher_gid"].hex()
            if not self._wheel_order.accept_capture(
                f"{boot}:{gid}",
                generation,
                timing.stamp_ns,
                timing.received_steady_ns,
            ):
                return
            p, q = message.pose.pose.position, message.pose.pose.orientation
            if not math.isclose(
                sum(value * value for value in (q.x, q.y, q.z, q.w)), 1.0, abs_tol=0.001
            ):
                self.invalidate_wheel()
                return
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self._odometry = LocalOdometry(
                frame=message.header.frame_id,
                child_frame=message.child_frame_id,
                pose=RobotPosePayload(x=p.x, y=p.y, yaw=yaw),
                **_sample_fields(timing, (gid, boot, str(generation)), info["receipt_sequence"]),
            )
        except (ValueError, TypeError, ValidationError):
            self.invalidate_wheel()

    def scan(self, message: Any, info: NativeReceiptInfo) -> None:
        raw = message.capture
        gid = info["publisher_gid"].hex()
        if not info["native_receipt_authenticated"] or not gid or raw.bridge_gid != gid:
            return
        boot, generation, sequence = raw.bridge_boot_id, raw.capture_generation, raw.sequence
        previous = self._scan_frontier
        if previous is not None and previous[0] == boot and (generation, sequence) <= previous[1:]:
            return
        if not raw.valid:
            self._scan_frontier = (boot, generation, sequence)
            self.invalidate_scan()
            return
        try:
            timing = received_sample(info)
            if not raw.raw_gid or not raw.source_epoch:
                return
            if not self._scan_order.accept_capture(
                boot,
                generation,
                timing.stamp_ns,
                timing.received_steady_ns,
            ):
                return
            self._scan_frontier = (boot, generation, sequence)
            self._lidar = LocalLidar(
                frame=raw.frame_id,
                points=_scan_points(message),
                **_sample_fields(
                    timing, (raw.raw_gid, gid, boot, raw.source_epoch, str(generation)), sequence
                ),
            )
        except (ValueError, TypeError, ValidationError):
            self.invalidate_scan()


class _SampleFields(TypedDict):
    source_id: str
    sequence: int
    stamp_ns: str
    sampled_at: float
    expires_at: float
    remaining_s: float


def _sample_fields(timing: SampleTime, source: tuple[str, ...], sequence: int) -> _SampleFields:
    sampled = timing.sample_steady_ns / 1e9
    expires = (timing.sample_steady_ns + round(default_policy().hard_age_s * 1e9)) / 1e9
    return _SampleFields(
        source_id=sha256(":".join(source).encode()).hexdigest(),
        sequence=sequence,
        stamp_ns=str(timing.stamp_ns),
        sampled_at=sampled,
        expires_at=expires,
        remaining_s=expires - sampled,
    )


def _scan_points(message: Any) -> list[ScanPointPayload]:
    # Keep the nearest finite return in each angular bucket, as in the map preview.
    ranges = message.ranges
    buckets: dict[int, tuple[int, float]] = {}
    for index, distance in enumerate(ranges):
        if not math.isfinite(distance) or not message.range_min <= distance <= message.range_max:
            continue
        bucket = index * 96 // len(ranges)
        if bucket not in buckets or distance < buckets[bucket][1]:
            buckets[bucket] = index, distance
    points = []
    for index, distance in buckets.values():
        angle = message.angle_min + index * message.angle_increment
        points.append(ScanPointPayload(x=distance * math.cos(angle), y=distance * math.sin(angle)))
    return points


def bind_local_observations(
    node: Any, *, wheel_topic: str, wheel_writer: str, wheel_namespace: str
) -> LocalObservationInput:
    from nav_msgs.msg import Odometry
    from senior_interfaces.msg import BoundedRawLaserScan
    from senior_sensor_ingress.native_receipt import subscribe

    inputs = LocalObservationInput()
    scan_writer = publisher("scan_receipt")

    # The native receiver checks the expected DDS identity before serializing
    # these two inputs, including negative raw capture notifications.
    subscribe(
        node,
        Odometry,
        wheel_topic,
        inputs.wheel,
        writer=wheel_writer,
        namespace=wheel_namespace,
        qos="sensor-exact",
        invalidate=inputs.invalidate_wheel,
    )
    subscribe(
        node,
        BoundedRawLaserScan,
        TOPICS.safety_raw_scan,
        inputs.scan,
        writer=scan_writer.name,
        namespace=scan_writer.namespace,
        qos="sensor-exact",
        invalidate=inputs.invalidate_scan,
    )
    return inputs
