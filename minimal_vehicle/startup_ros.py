"""One-shot data probes on the Agent's existing ROS node and spin loop."""

import json
import math
import os
import re
import time
from pathlib import Path

from minimal_vehicle.startup import INPUTS, Startup


def stamp(message):
    value = message.header.stamp
    return value.sec + value.nanosec * 1e-9


def valid_transform(transform):
    v, q = transform.translation, transform.rotation
    return (
        all(math.isfinite(x) for x in (v.x, v.y, v.z, q.x, q.y, q.z, q.w))
        and abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1) < 1e-3
    )


def lidar_frame(config):
    """Use the selected driver's actual parameters, before starting the driver."""
    path = os.environ.get("SENIOR_STARTUP_LIDAR_PARAMETERS")
    if path is None:
        # //Compatible: standalone callers do not have a supervised overlay.
        return config.get("lidar_frame", "laser")
    import yaml

    parameters = yaml.safe_load(Path(path).read_text())
    frames = set()

    def visit(value):
        if not isinstance(value, dict):
            return
        options = value.get("ros__parameters", {})
        if isinstance(options, dict) and "frame_id" in options:
            frame = options["frame_id"]
            if not isinstance(frame, str) or not frame:
                raise ValueError("invalid lidar frame in selected parameters")
            frames.add(frame)
        for child in value.values():
            visit(child)

    visit(parameters)
    if len(frames) > 1 or any(not isinstance(frame, str) or not frame for frame in frames):
        raise ValueError("ambiguous or invalid lidar frame in selected parameters")
    return next(iter(frames), "laser")


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b, strict=True))


def _rotation_rows(q):
    """Rotate a child-frame vector into its parent, including roll and pitch."""
    x, y, z, w = q.x, q.y, q.z, q.w
    scale = 2 / (x * x + y * y + z * z + w * w)
    return (
        (1 - scale * (y * y + z * z), scale * (x * y - z * w), scale * (x * z + y * w)),
        (scale * (x * y + z * w), 1 - scale * (x * x + z * z), scale * (y * z - x * w)),
        (scale * (x * z - y * w), scale * (y * z + x * w), 1 - scale * (x * x + y * y)),
    )


class StaticChain:
    """Accumulate valid static edges, including zero-stamped intermediate frames."""

    def __init__(self):
        self.parents = {}

    def update(self, message):
        for transform in message.transforms:
            parent, child = transform.header.frame_id, transform.child_frame_id
            if not parent or not child or parent == child:
                continue
            if not valid_transform(transform.transform):
                self.parents.pop(child, None)
            elif child in self.parents or len(self.parents) < 512:
                self.parents[child] = (parent, transform.transform)

    def _in_root(self, frame):
        """Express the origin and the two in-plane axes in the static tree root."""
        origin, x_axis, y_axis = (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)
        seen = set()
        while frame in self.parents:
            if frame in seen:
                return None
            seen.add(frame)
            frame, transform = self.parents[frame]
            rows = _rotation_rows(transform.rotation)
            t = transform.translation
            origin = tuple(
                _dot(row, origin) + d for row, d in zip(rows, (t.x, t.y, t.z), strict=True)
            )
            x_axis = tuple(_dot(row, x_axis) for row in rows)
            y_axis = tuple(_dot(row, y_axis) for row in rows)
        return frame, origin, x_axis, y_axis

    def projection(self, base, sensor):
        body, laser = self._in_root(base), self._in_root(sensor)
        if base == sensor or not body or not laser or body[0] != laser[0]:
            return None
        # Apply the inverse body rotation only after composing both 3-D paths.
        _, body_origin, x, y = body
        _, laser_origin, u, v = laser
        offset = tuple(s - b for s, b in zip(laser_origin, body_origin, strict=True))
        values = [_dot(x, offset), _dot(y, offset), _dot(x, u), _dot(x, v), _dot(y, u), _dot(y, v)]
        return values if all(map(math.isfinite, values)) else None


class StartupObserver:
    def __init__(self, node, config):
        from lslidar_msgs.msg import CompensatedSweep, TimedSweep
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        from tf2_msgs.msg import TFMessage

        self.node = node
        self.gate = Startup(
            os.environ["SENIOR_STARTUP_RUN"], float(os.environ["SENIOR_STARTUP_TIME"])
        )
        self.path = Path(os.environ["SENIOR_STARTUP_RECEIPT"])
        self.subscriptions = {}
        self.closed = False
        state_path = os.environ.get("SENIOR_STARTUP_STATE")
        self.state_path = Path(state_path) if state_path else None
        self.readiness_since = None
        self.owner_times = {}
        self.chassis_generation = None
        self._receipt_dirty = False
        self._subscription_epoch = 0
        # Native VehicleTelemetry publishes this fixed body and odometry frame.
        self.base, self.odom = "base_footprint", "odom_combined"
        self.sensor = lidar_frame(config)
        self.static_chain = StaticChain()
        self.body_from_lidar_xy = None

        def subscribe(name, kind, topic, callback, qos=qos_profile_sensor_data):
            epoch = self._subscription_epoch
            source = {
                "wheel": "chassis",
                "imu": "chassis",
                "installation": "chassis",
                "raw": "lidar",
            }.get(name, "localization")

            def receive(message):
                if self.closed or epoch != self._subscription_epoch or name in self.gate.inputs:
                    return
                owner_start = None
                if self.state_path is not None:
                    owner_start = self.owner_times.get(source)
                    if owner_start is None:
                        return
                previous = self.gate.snapshot()
                timestamp, valid = callback(message)
                if name != "installation" and owner_start is not None:
                    if timestamp < owner_start / 1e9:
                        return
                accepted = self.gate.observe(name, timestamp, valid=valid)
                if previous != self.gate.snapshot():
                    self._write_receipt()
                if accepted:
                    self._retire(name)
                if INPUTS <= self.gate.inputs:
                    self._retire_all()
                    if self.state_path is None:
                        # //Compatible: standalone startup has a single observation round.
                        self.close()

            self.subscriptions[name] = node.create_subscription(kind, topic, receive, qos)

        def subscribe_all():
            subscribe("wheel", Odometry, config.get("odom_topic") or "/odom", self._odometry)
            subscribe(
                "imu",
                Imu,
                config.get("imu_calibration", {}).get("raw_topic", "/imu/data_raw"),
                self._imu,
            )
            subscribe("raw", TimedSweep, "/lidar/timed_sweep", self._raw)
            topic = os.environ.get("SENIOR_TERRAIN_SWEEP")
            if topic:
                from lslidar_msgs.msg import TerrainSweep

                def terrain(record):
                    sweep = record.sweep
                    when, valid = self._compensated(sweep)
                    return when, valid and sweep.algorithm_version == 2 and len(
                        record.decisions
                    ) == len(sweep.beams)

                subscribe("compensated", TerrainSweep, topic, terrain)
            else:
                # //Compatible Original projection channel and message type.
                subscribe(
                    "compensated", CompensatedSweep, "/lidar/compensated_sweep", self._compensated
                )
            subscribe(
                "fused_odom",
                Odometry,
                "/odom_combined",
                lambda message: self._odometry(message, self.odom),
            )
            subscribe("fused_tf", TFMessage, "/tf", self._tf)
            if self.state_path is None or self.chassis_generation is not None:
                subscribe(
                    "installation",
                    TFMessage,
                    "/tf_static",
                    self._installation,
                    QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                )

        self._subscribe_all = subscribe_all
        if self.state_path is None:
            self._subscribe_all()
        else:
            self.refresh()
        self._write_receipt()

    def _reset_probes(self, since: int | None) -> None:
        self.readiness_since = since
        self._subscription_epoch += 1
        self._retire_all()
        cutoff = time.time() if since is None else since / 1e9
        self.gate.started_at = max(self.gate.started_at, cutoff)
        self.gate.inputs.clear()
        self.gate.rejected.clear()
        self.gate.fusion.clear()
        self.static_chain.parents.clear()
        self.body_from_lidar_xy = None
        if since is not None:
            self._subscribe_all()
        self._write_receipt()

    def _read_supervisor_state(self, path: Path) -> tuple[int, dict] | None:
        try:
            state = json.loads(path.read_text())
        except (OSError, ValueError):
            return None
        if not isinstance(state, dict) or state.get("run_id") != self.gate.run_id:
            return None
        since, owners = state.get("readiness_since"), state.get("owners")
        if type(since) is not int or not 0 < since < 2**63 or not isinstance(owners, dict):
            return None
        for owner in owners.values():
            if (
                not isinstance(owner, dict)
                or type(owner.get("pid")) is not int
                or owner["pid"] <= 0
                or type(owner.get("started_at")) is not int
                or not 0 < owner["started_at"] < 2**63
                or not isinstance(owner.get("generation"), str)
                or not re.fullmatch(r"[0-9a-f]{32}", owner["generation"])
            ):
                return None
        return since, owners

    def refresh(self) -> str | None:
        """Re-arm probes and return the current chassis group generation."""
        if self.state_path is None:
            if self._receipt_dirty:
                self._write_receipt()
            return None
        state = self._read_supervisor_state(self.state_path)
        if state is None:
            self.owner_times.clear()
            self.chassis_generation = None
            if self.readiness_since is not None:
                self._reset_probes(None)
            elif self._receipt_dirty:
                self._write_receipt()
            return None
        since, owners = state
        generation = owners.get("chassis", {}).get("generation")
        new_chassis = generation != self.chassis_generation
        self.chassis_generation = generation
        self.owner_times = {name: owner["started_at"] for name, owner in owners.items()}
        # Open a fresh static TF reader after the old group was reclaimed.
        # Transient-local delivery includes a new group's TF published before registration.
        if since != self.readiness_since or new_chassis:
            self._reset_probes(since)
        elif self._receipt_dirty:
            self._write_receipt()
        return generation

    def _write_receipt(self):
        temporary = self.path.with_suffix(".pending")
        receipt = {
            **self.gate.snapshot(),
            "readiness_since": self.readiness_since,
            "body_from_lidar_xy": self.body_from_lidar_xy,
            "frames": {
                "body": self.base,
                "odom": self.odom,
                "lidar": self.sensor,
            },
        }
        try:
            temporary.write_text(json.dumps(receipt))
            temporary.replace(self.path)
        except OSError:
            self._receipt_dirty = True
        else:
            self._receipt_dirty = False

    def _odometry(self, message, parent=None):
        twist = message.twist.twist
        valid = message.child_frame_id == self.base and all(
            math.isfinite(v) for v in (twist.linear.x, twist.linear.y, twist.angular.z)
        )
        valid = valid and (parent is None or message.header.frame_id == parent)
        return stamp(message), valid

    def _imu(self, message):
        v, a = message.angular_velocity, message.linear_acceleration
        return stamp(message), all(math.isfinite(x) for x in (v.x, v.y, v.z, a.x, a.y, a.z))

    def _installation(self, message):
        self.static_chain.update(message)
        # Static TF has no acquisition age. Old owned publishers must have exited
        # before this run; dynamic evidence separately checks the current run time.
        self.body_from_lidar_xy = self.static_chain.projection(self.base, self.sensor)
        return self.gate.started_at, self.body_from_lidar_xy is not None

    def _tf(self, message):
        timestamps = []
        for transform in message.transforms:
            if (
                transform.header.frame_id == self.odom
                and transform.child_frame_id == self.base
                and valid_transform(transform.transform)
            ):
                timestamps.append(stamp(transform))
        return (max(timestamps), True) if timestamps else (self.gate.started_at, False)

    def _raw(self, message):
        valid = bool(
            message.source
            and len(message.source) <= 256
            and message.frame_id == self.sensor
            and 0 < message.projection_bins <= 65535
            and 0 < len(message.beams) <= 32800
        )
        valid = valid and all(
            all(math.isfinite(v) for v in (b.time, b.received_at, b.angle, b.time_uncertainty))
            and 0 < b.time <= b.received_at <= message.end_time
            and b.time_uncertainty >= 0
            and b.state in (0, 1, 2)
            for b in message.beams
        )
        return message.end_time, valid

    def _compensated(self, message):
        # The embedded raw circle is sufficient evidence even after the raw probe
        # retires or a newly enumerated source replaces the first circle's source.
        raw_stamp, valid = self._raw(message.raw)
        valid = valid and raw_stamp >= self.gate.started_at and bool(message.prediction_source)
        valid = (
            valid
            and message.header.frame_id == self.base
            and abs(stamp(message) - raw_stamp) < 1e-6
        )
        valid = (
            valid
            and len(message.beams) == len(message.raw.beams)
            and any(
                b.geometry_valid
                and b.state in (1, 2)
                and all(
                    math.isfinite(v)
                    for v in (
                        b.origin_x,
                        b.origin_y,
                        b.origin_yaw,
                        b.endpoint_x,
                        b.endpoint_y,
                        b.position_uncertainty,
                        b.yaw_uncertainty,
                    )
                )
                and b.position_uncertainty >= 0
                and b.yaw_uncertainty >= 0
                for b in message.beams
            )
        )
        return stamp(message), valid

    def _retire(self, name):
        subscription = self.subscriptions.pop(name, None)
        if subscription is not None:
            self.node.destroy_subscription(subscription)

    def _retire_all(self):
        for name in tuple(self.subscriptions):
            self._retire(name)

    def close(self):
        self.closed = True
        self._retire_all()
        self.static_chain.parents.clear()
