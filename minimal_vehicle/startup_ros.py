"""One-shot data probes on the Agent's existing ROS node and spin loop."""

import json
import math
import os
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
        # Native VehicleTelemetry publishes this fixed body and odometry frame.
        self.base, self.odom = "base_footprint", "odom_combined"
        self.sensor = lidar_frame(config)
        self.static_chain = StaticChain()
        self.body_from_lidar_xy = None

        def subscribe(name, kind, topic, callback, qos=qos_profile_sensor_data):
            def receive(message):
                # A callback already queued when retired must remain harmless.
                if self.closed or name in self.gate.inputs:
                    return
                previous = self.gate.snapshot()
                timestamp, valid = callback(message)
                accepted = self.gate.observe(name, timestamp, valid=valid)
                if previous != self.gate.snapshot():
                    self._write_receipt()
                if accepted:
                    self._retire(name)
                if INPUTS <= self.gate.inputs:
                    self.close()

            self.subscriptions[name] = node.create_subscription(kind, topic, receive, qos)

        subscribe("wheel", Odometry, config.get("odom_topic") or "/odom", self._odometry)
        subscribe(
            "imu",
            Imu,
            config.get("imu_calibration", {}).get("raw_topic", "/imu/data_raw"),
            self._imu,
        )
        subscribe("raw", TimedSweep, "/lidar/timed_sweep", self._raw)
        subscribe("compensated", CompensatedSweep, "/lidar/compensated_sweep", self._compensated)
        subscribe(
            "fused_odom",
            Odometry,
            "/odom_combined",
            lambda message: self._odometry(message, self.odom),
        )
        subscribe("fused_tf", TFMessage, "/tf", self._tf)
        subscribe(
            "installation",
            TFMessage,
            "/tf_static",
            self._installation,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._write_receipt()

    def _write_receipt(self):
        temporary = self.path.with_suffix(".pending")
        receipt = {
            **self.gate.snapshot(),
            "body_from_lidar_xy": self.body_from_lidar_xy,
            "frames": {
                "body": self.base,
                "odom": self.odom,
                "lidar": self.sensor,
            },
        }
        temporary.write_text(json.dumps(receipt))
        temporary.replace(self.path)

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

    def close(self):
        if self.closed:
            return
        self.closed = True
        for name in tuple(self.subscriptions):
            self._retire(name)
        self.static_chain.parents.clear()
