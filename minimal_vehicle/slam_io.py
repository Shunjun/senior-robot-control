"""ROS 2 Humble slam_toolbox adapter with a private process and topics per selection."""

from __future__ import annotations

import asyncio
import json
import time
from collections import deque
from collections.abc import Awaitable, Callable
from contextlib import suppress
from dataclasses import dataclass
from hashlib import sha256
from math import atan2, cos, hypot, isfinite, nextafter, remainder, sin, tau
from pathlib import Path
from secrets import token_hex
from struct import pack
from threading import Thread
from time import monotonic
from typing import TYPE_CHECKING
from uuid import UUID, uuid4

from senior_contracts.snapshot import RobotPosePayload, ScanPointPayload

from minimal_vehicle.observation_journal import JournalRecord
from minimal_vehicle.raster import CellDisplay, Geometry, Raster, decode_cell_display
from minimal_vehicle.stable_checkpoint import (
    MAX_RECORD,
    RECORD_HEADER,
    FixedCapture,
    NativeJournalCut,
    observation_metadata,
)
from minimal_vehicle.telemetry import LIDAR_DISPLAY_SECONDS, scan_preview

if TYPE_CHECKING:
    from builtin_interfaces.msg import Time as TimeMessage
    from geometry_msgs.msg import Point, PoseWithCovarianceStamped, Quaternion, Transform, Vector3
    from nav_msgs.msg import OccupancyGrid
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String


@dataclass(frozen=True)
class SealedObservations:
    owner: str
    first: int
    last: int
    digest: str
    records: tuple[bytes, ...]
    poisoned: bool
    content_identity: tuple[str, int] | None = None

    # 限制日志响应大小，核验批次身份、序号和记录元数据，保留异常标志。
    @classmethod
    def decode(cls, message: str) -> SealedObservations:
        if len(message) > 2 * MAX_RECORD + 32768:
            raise ValueError("oversized journal drain")
        data = json.loads(message)
        if not isinstance(data, dict):
            raise ValueError("invalid journal drain")
        entries, owner = data.get("records"), data.get("owner_id")
        first, last = data.get("first_sequence"), data.get("last_sequence")
        if (
            type(data.get("version")) is not int
            or data["version"] != 1
            or not isinstance(entries, list)
            or len(entries) > 128
            or not isinstance(owner, str)
            or str(UUID(owner)) != owner
            or type(first) is not int
            or type(last) is not int
            or (not entries and (first, last) != (0, 0))
            or (entries and (not 1 <= first <= last < 1 << 64 or last - first + 1 != len(entries)))
        ):
            raise ValueError("invalid sealed journal batch")
        proof, records, poisoned = sha256(), [], False
        content_identity = None
        for source, entry in enumerate(entries, first):
            if (
                not isinstance(entry, dict)
                or type(entry.get("sequence")) is not int
                or entry["sequence"] != source
                or not isinstance(entry.get("payload_hex"), str)
            ):
                raise ValueError("sealed batch source differs")
            payload = bytes.fromhex(entry["payload_hex"])
            metadata = observation_metadata(payload, source)
            identity = None
            if "map_id" in metadata or "content_generation" in metadata:
                identity = metadata.get("map_id"), metadata.get("content_generation")
                if (
                    not isinstance(identity[0], str)
                    or not identity[0]
                    or type(identity[1]) is not int
                    or identity[1] < 0
                ):
                    raise ValueError("invalid journal record content identity")
            if records and identity != content_identity:
                raise ValueError("sealed batch spans map content generations")
            content_identity = identity
            if metadata.get("owner_id") != owner:
                raise ValueError("observation owner differs from sealed batch")
            if metadata.get("error") or (
                metadata.get("legacy") is False and metadata.get("fixed_status") != 0
            ):
                poisoned = True
            proof.update(pack("<QI", source, len(payload)))
            proof.update(payload)
            records.append(payload)
        if (
            len(records) > 1 and sum(map(len, records)) > 256 << 10
        ) or proof.hexdigest() != data.get("batch_sha256"):
            raise ValueError("sealed batch size or checksum differs")
        return cls(
            owner, first, last, proof.hexdigest(), tuple(records), poisoned, content_identity
        )


@dataclass(frozen=True)
class MappedScan:
    sequence: int
    sampled_at: float
    hit_count: int
    points: list[ScanPointPayload]

    # 按采样时刻计算雷达显示期限，向下修正浮点舍入导致的超时。
    @property
    def expires_at(self) -> float:
        deadline = self.sampled_at + LIDAR_DISPLAY_SECONDS
        if deadline - self.sampled_at > LIDAR_DISPLAY_SECONDS:
            deadline = nextafter(deadline, self.sampled_at)
        return deadline


@dataclass(frozen=True)
class MappedObservation:
    source_id: str
    pose: RobotPosePayload
    scan: MappedScan | None = None


@dataclass(frozen=True)
class ReceivedScan:
    sequence: int
    sampled_at: float
    message: LaserScan


class SlamError(RuntimeError):
    """The SDK process, service or map output failed."""


@dataclass(frozen=True)
class SlamConfig:
    map_frame: str
    odom_frame: str
    base_frame: str
    resolution: float = 0.05
    map_update_interval: float = 2.0
    service_timeout: float = 30.0
    tf_topic: str = "/tf"
    tf_static_topic: str = "/tf_static"
    native_executable: str | None = None

    # 校验坐标系、更新周期和服务超时，保证能等待两轮地图更新。
    def __post_init__(self) -> None:
        frames = (self.map_frame, self.odom_frame, self.base_frame)
        if (
            any(not isinstance(frame, str) or not frame.strip() for frame in frames)
            or len(set(frames)) != 3
        ):
            raise ValueError("mapping requires distinct map, odom and base frames")
        for value in (self.resolution, self.map_update_interval, self.service_timeout):
            if not isfinite(value) or value <= 0:
                raise ValueError(
                    "SLAM resolution, update interval and service timeout must be positive"
                )
        if self.service_timeout <= 2 * self.map_update_interval:
            raise ValueError("SLAM service timeout must cover two map updates")


# 拒绝零范数或非有限旋转，将四元数归一化。
def _rotation(q: Quaternion) -> tuple[float, float, float, float]:
    norm = hypot(q.x, q.y, q.z, q.w)
    if not isfinite(norm) or norm == 0:
        raise ValueError("invalid ROS orientation")
    return q.x / norm, q.y / norm, q.z / norm, q.w / norm


# 从位置和单位四元数提取平面坐标与航向。
def _pose(position: Point | Vector3, q: Quaternion) -> RobotPosePayload:
    x, y, z, w = _rotation(q)
    return RobotPosePayload(
        x=position.x,
        y=position.y,
        yaw=atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    )


# 提取占据栅格的原点和分辨率，将原始字节切片供地图读取。
def occupancy_raster(message: OccupancyGrid, previous: Raster | None = None) -> Raster:
    """Convert a real OccupancyGrid outside the control/heartbeat event loop."""
    info = message.info
    origin = _pose(info.origin.position, info.origin.orientation)
    geometry = Geometry(info.width, info.height, info.resolution, origin.x, origin.y, origin.yaw)
    return Raster.build(geometry, memoryview(message.data).tobytes(), previous)


# 由同一车体在地图和里程计中的位姿反求两坐标系间的变换。
def _map_from_odom(map_base: RobotPosePayload, odom_base: RobotPosePayload) -> RobotPosePayload:
    yaw = remainder(map_base.yaw - odom_base.yaw, tau)
    c, s = cos(yaw), sin(yaw)
    return RobotPosePayload(
        x=map_base.x - (c * odom_base.x - s * odom_base.y),
        y=map_base.y - (s * odom_base.x + c * odom_base.y),
        yaw=yaw,
    )


# 将里程计位姿经锚点旋转和平移到地图坐标系并规范航向。
def _map_pose(anchor: RobotPosePayload, base: Transform) -> RobotPosePayload:
    odom_base = _pose(base.translation, base.rotation)
    c, s = cos(anchor.yaw), sin(anchor.yaw)
    return RobotPosePayload(
        x=anchor.x + c * odom_base.x - s * odom_base.y,
        y=anchor.y + s * odom_base.x + c * odom_base.y,
        yaw=remainder(anchor.yaw + odom_base.yaw, tau),
    )


# 组合雷达安装旋转、平移和车体位姿，将扫描点投影到目标平面。
def _project_scan_points(
    points: list[ScanPointPayload], pose: RobotPosePayload, laser: Transform
) -> list[ScanPointPayload]:
    x, y, z, w = _rotation(laser.rotation)
    # Transform the laser plane using its full rotation, including inverted mounting.
    xx, xy = 1 - 2 * (y * y + z * z), 2 * (x * y - w * z)
    yx, yy = 2 * (x * y + w * z), 1 - 2 * (x * x + z * z)
    c, s = cos(pose.yaw), sin(pose.yaw)
    ox = pose.x + c * laser.translation.x - s * laser.translation.y
    oy = pose.y + s * laser.translation.x + c * laser.translation.y
    a, b = c * xx - s * yx, c * xy - s * yy
    d, e = s * xx + c * yx, s * xy + c * yy
    return [
        ScanPointPayload(x=ox + a * point.x + b * point.y, y=oy + d * point.x + e * point.y)
        for point in points
    ]


# 把 ROS 时间的秒与纳秒合成整数时间。
def _stamp_ns(stamp) -> int:
    return stamp.sec * 1_000_000_000 + stamp.nanosec


# 核对两帧扫描参数与回波差异，并要求有效回波覆盖足够扇区和距离跨度。
def _same_lidar_view(saved, sample) -> bool:
    if (
        sample.header.frame_id != saved.header.frame_id
        or len(sample.ranges) != len(saved.ranges)
        or not sample.ranges
        or any(
            getattr(saved, k) != getattr(sample, k)
            for k in ("angle_min", "angle_increment", "range_min", "range_max")
        )
        or abs(sample.angle_increment) * len(sample.ranges) < 3.14
    ):
        return False
    sectors = [0] * 8
    observed = matched = 0
    near, far = float("inf"), 0.0
    for index, (old, new) in enumerate(zip(saved.ranges, sample.ranges, strict=True)):
        old_hit = isfinite(old) and saved.range_min <= old < saved.range_max
        new_hit = isfinite(new) and sample.range_min <= new < sample.range_max
        if not (old_hit or new_hit):
            continue
        observed += 1
        if old_hit and new_hit and abs(old - new) <= 0.06:
            matched += 1
            sectors[index * 8 // len(sample.ranges)] += 1
            near, far = min(near, old), max(far, old)
    return (
        matched >= 24
        and matched >= 0.9 * observed
        and sum(n >= 3 for n in sectors) >= 6
        and far - near >= 0.30
    )


class SlamIO:
    """Own the SDK child processes and spin the grid/services on a separate ROS executor."""

    # 加载 ROS 接口和 SLAM 可执行文件，准备变换缓存并启动回调线程。
    def __init__(self, config: SlamConfig) -> None:
        import rclpy
        from ament_index_python.packages import get_package_prefix
        from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
        from nav_msgs.msg import OccupancyGrid
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rclpy.serialization import deserialize_message, serialize_message
        from rclpy.time import Time
        from sensor_msgs.msg import LaserScan
        from slam_toolbox.srv import DeserializePoseGraph, Pause, SerializePoseGraph
        from std_msgs.msg import String, UInt8MultiArray, UInt64
        from std_srvs.srv import Trigger
        from tf2_ros import Buffer, TransformException, TransformListener

        self.config = config
        self.native = config.native_executable is not None
        self._executable = (
            Path(config.native_executable).expanduser().resolve()
            if config.native_executable is not None
            else Path(get_package_prefix("slam_toolbox"))
            / "lib/slam_toolbox/async_slam_toolbox_node"
        )
        if not self._executable.is_file():
            raise OSError(f"SLAM executable is missing: {self._executable}")
        self.grid_type = OccupancyGrid
        self.grid_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._serialize_message = serialize_message
        self._deserialize_message = deserialize_message
        self._transform_type = TransformStamped
        self._qualify_recovery: Callable[[list[dict], int, Transform], Awaitable[None]] | None = (
            None
        )
        self._passive_scans: deque = deque(maxlen=4)
        self.scan_type = LaserScan
        self.scan_qos = qos_profile_sensor_data
        self.pose_type = PoseWithCovarianceStamped
        self.serialize_type = SerializePoseGraph
        self.deserialize_type = DeserializePoseGraph
        self.pause_type = Pause
        self.string_type = String
        self.byte_type = UInt8MultiArray
        self.trigger_type, self.ack_type = Trigger, UInt64
        self.loop = asyncio.get_running_loop()
        self.node = rclpy.create_node(
            "minimal_vehicle_slam",
            cli_args=[
                "--ros-args",
                "-r",
                f"/tf:={config.tf_topic}",
                "-r",
                f"/tf_static:={config.tf_static_topic}",
            ],
        )
        self._time_type = Time
        self._transform_error = TransformException
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self.node)
        self.active: SlamSession | None = None
        self.node.create_timer(0.05, self._update_observation)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._thread = Thread(target=self._executor.spin, name="minimal_vehicle_slam")
        self._thread.start()

    # 按传感器时间查询指定帧到里程计的变换，拒绝空帧和零时间。
    def odom_transform(self, frame: str, stamp: TimeMessage) -> Transform | None:
        # A ROS zero time requests the latest TF, which cannot qualify a stamped scan.
        if not frame or (stamp.sec == 0 and stamp.nanosec == 0):
            return None
        return self._transform(self.config.odom_frame, frame, self._time_type.from_msg(stamp))

    # 使用零查询时间获取两帧之间最新可用变换。
    def latest_transform(self, target: str, frame: str) -> Transform | None:
        return self._transform(target, frame, self._time_type())

    # 检查保存时间属于本次开机，限时收集两帧新扫描及精确变换以核实静止交接。
    async def confirm_continuation(self, payload: bytes, sequence: int) -> int:
        """Qualify a stationary, same-host-clock handoff using passive scans and exact TF."""
        meta = observation_metadata(payload, sequence)
        _, _, _, metadata_len, scan_len, _, _ = RECORD_HEADER.unpack_from(payload)
        offset = RECORD_HEADER.size + metadata_len
        saved = self._deserialize_message(payload[offset : offset + scan_len], self.scan_type)
        recorded_mount = self._deserialize_message(
            bytes.fromhex(meta["base_laser_cdr_hex"]), self._transform_type
        )
        old_stamp, old_steady = meta["source_stamp_ns"], meta["sampled_steady_ns"]
        if (
            type(old_stamp) is not int
            or type(old_steady) is not int
            or old_steady <= 0
            or _stamp_ns(saved.header.stamp) != old_stamp
            or not hasattr(time, "CLOCK_BOOTTIME")
            or recorded_mount.header.frame_id != self.config.base_frame
            or recorded_mount.child_frame_id != saved.header.frame_id
        ):
            raise SlamError("missing matching source clock or installation geometry")
        raw = meta["raw_odom"]
        if (
            not isinstance(raw, list)
            or len(raw) != 3
            or not all(type(x) in (float, int) and isfinite(x) for x in raw)
        ):
            raise SlamError("invalid recorded odometry")
        # A pre-reboot ROS wall timestamp cannot bridge to this kernel's monotonic clock.
        boot_wall = time.time_ns() - time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        if old_stamp <= boot_wall:
            raise SlamError("recorded source predates this kernel boot")
        earliest = time.monotonic_ns()
        deadline = monotonic() + self.config.service_timeout
        last_stamp = old_stamp
        witnesses = []
        while monotonic() < deadline:
            for received, scan in tuple(self._passive_scans):
                stamp = _stamp_ns(scan.header.stamp)
                if received <= earliest or stamp <= last_stamp:
                    continue
                # TF can arrive just behind the lidar. Retry the exact stamp until available.
                base = self.odom_transform(self.config.base_frame, scan.header.stamp)
                mount = self._transform(
                    self.config.base_frame,
                    scan.header.frame_id,
                    self._time_type.from_msg(scan.header.stamp),
                )
                if base is None or mount is None:
                    continue
                earliest, last_stamp = received, stamp
                pose = _pose(base.translation, base.rotation)
                original = recorded_mount.transform
                mount_error = sum(
                    (getattr(mount.translation, k) - getattr(original.translation, k)) ** 2
                    for k in "xyz"
                )
                alignment = abs(
                    sum(
                        a * b
                        for a, b in zip(
                            _rotation(mount.rotation), _rotation(original.rotation), strict=True
                        )
                    )
                )
                if (
                    received <= old_steady
                    or abs((stamp - old_stamp) - (received - old_steady)) > 500_000_000
                    or abs(time.time_ns() - stamp) > 1_000_000_000
                    or time.monotonic_ns() - received > 1_000_000_000
                    or hypot(pose.x - raw[0], pose.y - raw[1]) > 0.03
                    or abs(remainder(pose.yaw - raw[2], tau)) > tau / 120
                    or not all(isfinite(x) for x in (pose.x, pose.y, pose.yaw, mount_error))
                    or mount_error > 0.002**2
                    or alignment < 0.99999
                    or not _same_lidar_view(saved, scan)
                ):
                    raise SlamError(
                        "clock, odometry, mounting or lidar scene cannot confirm stationary handoff"
                    )

                # 补齐父子坐标系和时间戳，将变换序列化为十六进制见证数据。
                def stamped_tf(parent, child, transform, stamp=scan.header.stamp):
                    message = self._transform_type()
                    message.header.frame_id, message.child_frame_id = parent, child
                    message.header.stamp = stamp
                    message.transform = transform
                    return self._serialize_message(message).hex()

                witnesses.append(
                    dict(
                        scan=self._serialize_message(scan).hex(),
                        odom=stamped_tf(self.config.odom_frame, self.config.base_frame, base),
                        mount=stamped_tf(self.config.base_frame, scan.header.frame_id, mount),
                        steady_ns=received,
                    )
                )
                if len(witnesses) == 2:
                    if self._qualify_recovery is None:
                        raise SlamError("no private owner for handoff witnesses")
                    await asyncio.wait_for(
                        self._qualify_recovery(witnesses, stamp, base),
                        max(0, deadline - monotonic()),
                    )
                    if (
                        time.monotonic_ns() - received > 1_000_000_000
                        or abs(time.time_ns() - stamp) > 1_000_000_000
                    ):
                        # A query reply can be late even when its measurement was valid.
                        # Collect a new pair within the original monotonic deadline.
                        witnesses.clear()
                        earliest = time.monotonic_ns()
                        break
                    return stamp
            await asyncio.sleep(0.02)
        raise SlamError("no two fresh stamped scans with exact TF to confirm stationary handoff")

    # 查找雷达到车体的最新安装变换，将预览点投影到车体坐标系。
    def project_local_scan(
        self, frame: str, points: list[ScanPointPayload]
    ) -> tuple[str, list[ScanPointPayload]] | None:
        base_frame = self.config.base_frame
        mount = self.latest_transform(base_frame, frame)
        if mount is None:
            return None
        origin = RobotPosePayload(x=0, y=0, yaw=0)
        return base_frame, _project_scan_points(points, origin, mount)

    # 查询指定时刻的坐标变换，不可用或参数无效时返回空值。
    def _transform(self, target: str, frame: str, stamp: Time) -> Transform | None:
        try:
            return self._tf.lookup_transform(target, frame, stamp).transform
        except (self._transform_error, ValueError):
            return None

    # 仅通知仍存活的活动会话刷新观测。
    def _update_observation(self) -> None:
        session = self.active
        if session is not None and session.alive:
            session.update_observation()

    # 创建并启动独立会话，启动异常时先释放会话资源。
    async def start(self, graph: Path | None, changed: Callable[[], None]) -> SlamSession:
        session = SlamSession(self, changed)
        try:
            await session.start(graph)
        except BaseException:
            await session.close()
            raise
        return session

    # 记录扫描和本地接收时刻供交接验证，并转发给活动会话。
    def forward_scan(self, message: LaserScan) -> None:
        self._passive_scans.append((time.monotonic_ns(), message))
        if self.active is not None:
            self.active.forward_scan(message)

    # 关闭活动会话，等待回调线程结束后销毁节点。
    async def close(self) -> None:
        if self.active is not None:
            await self.active.close()
            self.active = None
        await asyncio.to_thread(self._executor.shutdown)
        await asyncio.to_thread(self._thread.join)
        self.node.destroy_node()


class SlamSession:
    """One child, its own scan input and its own transient-local map publisher."""

    # 初始化进程、恢复和显示状态，按后端配置创建会话专属 ROS 接口。
    def __init__(self, io: SlamIO, changed: Callable[[], None]) -> None:
        self._io = io
        self._changed = changed
        self._process: asyncio.subprocess.Process | None = None
        self._watch: asyncio.Task | None = None
        self._closed = False
        self._forwarding = True
        self._recovering_pose = False
        self._live_after_ns: int | None = None
        self.journal_owner: str | None = None
        self.journal_poisoned = False
        self._journal_identity: tuple[str, int] | None = None
        self.pending_serialization: asyncio.Future | None = None
        self._map_seen = asyncio.Event()
        self.latest: OccupancyGrid | None = None
        self.stable_grid: OccupancyGrid | CellDisplay | None = None
        self.cell_owner: bool | None = False
        self.display_changed: Callable[[], None] | None = None
        self.fixed_hint: tuple[str, int, int] | None = None
        self.restored_fixed: FixedCapture | None = None
        self._source_id = token_hex(32)
        self._sdk_pose: PoseWithCovarianceStamped | None = None
        self._map_from_odom: RobotPosePayload | None = None
        self._scan: ReceivedScan | None = None
        self.observation: MappedObservation | None = None
        self._namespace = f"/mv_slam_{uuid4().hex}"
        self._scan_topic = self._namespace + "/scan"
        self._map_topic = self._namespace + "/map"
        node = io.node
        self._publisher = node.create_publisher(io.scan_type, self._scan_topic, io.scan_qos)
        self._subscription = node.create_subscription(
            io.grid_type, self._map_topic, self._receive, io.grid_qos
        )
        self._pose_subscription = node.create_subscription(
            io.pose_type,
            self._namespace + "/pose",
            self._receive_pose,
            10,
        )
        self._serialize = node.create_client(
            io.serialize_type, self._namespace + "/slam_toolbox/serialize_map"
        )
        self._pause = node.create_client(
            io.pause_type, self._namespace + "/slam_toolbox/pause_new_measurements"
        )
        self._command = self._state = self._result_subscription = None
        self._request_id: str | None = None
        self._result_event = asyncio.Event()
        self._drain = self._ack = None
        self._deserialize = None
        self._fixed_subscription = None
        self._stable_subscription = None
        self._cell_subscription = None
        if io.native:
            self._command = node.create_publisher(
                io.string_type, self._namespace + "/journal/command", 10
            )
            self._state = node.create_client(io.trigger_type, self._namespace + "/journal/state")
            self._result_subscription = node.create_subscription(
                io.string_type, self._namespace + "/journal/result", self._receive_result, 10
            )
            self._drain = node.create_client(io.trigger_type, self._namespace + "/journal/drain")
            self._ack = node.create_publisher(io.ack_type, self._namespace + "/journal/ack", 10)
            self._stable_subscription = node.create_subscription(
                io.grid_type, self._namespace + "/stable_map", self._receive_stable, io.grid_qos
            )
            self._cell_subscription = node.create_subscription(
                io.byte_type, self._namespace + "/stable_cells_v1", self._receive_cells, io.grid_qos
            )
            self._deserialize = node.create_client(
                io.deserialize_type,
                self._namespace + "/slam_toolbox/deserialize_map",
            )
            self._fixed_subscription = node.create_subscription(
                io.string_type,
                self._namespace + "/stable_observation",
                self._receive_fixed,
                10,
            )

    # 检查会话尚未关闭且子进程已创建并仍在运行。
    @property
    def alive(self) -> bool:
        return not self._closed and self._process is not None and self._process.returncode is None

    # 按后端及恢复文件准备启动参数，拉起进程并限时等待启动证据。
    async def start(self, graph: Path | None) -> None:
        # Until the first owner receipt, a fresh native child cannot be mistaken
        # for historical stock merely because its SDK /map arrives first.
        self.cell_owner = None if self._io.native and graph is None else False
        config = self._io.config
        parameters = {
            "scan_topic": self._scan_topic,
            "map_name": self._map_topic,
            "map_frame": config.map_frame,
            "odom_frame": config.odom_frame,
            "base_frame": config.base_frame,
            "resolution": float(config.resolution),
            "map_update_interval": float(config.map_update_interval),
            "transform_publish_period": 0.0,
            "use_map_saver": "false",
        }
        if graph is not None and self._deserialize is None:
            parameters.update(map_file_name=str(graph), map_start_at_dock="true")
        arguments = [
            "--ros-args",
            "-r",
            f"__ns:={self._namespace}",
            "-r",
            f"/tf:={config.tf_topic}",
            "-r",
            f"/tf_static:={config.tf_static_topic}",
        ]
        for name, value in parameters.items():
            arguments.extend(("-p", f"{name}:={value}"))
        self._process = await asyncio.create_subprocess_exec(str(self._io._executable), *arguments)
        self._watch = asyncio.create_task(self._watch_exit())
        try:
            await asyncio.wait_for(self._startup(graph), config.service_timeout)
        except asyncio.TimeoutError as exc:
            raise SlamError("slam_toolbox did not produce the required startup evidence") from exc

    # 等待必要服务就绪，按可用接口选择反序列化或原生恢复。
    async def _startup(self, graph: Path | None) -> None:
        await self._wait_ready(graph is not None and self._deserialize is None)
        if graph is not None and self._deserialize is not None:
            await self._restore_native(graph)

    # 在进程存活期间轮询服务就绪条件，提前退出时报告启动失败。
    async def _wait_ready(self, restoring: bool) -> None:
        while self.alive:
            if (
                self._serialize.service_is_ready()
                and (self._deserialize is None or self._deserialize.service_is_ready())
                and (self.latest is not None or not restoring)
            ):
                return
            await asyncio.sleep(0.05)
        raise SlamError("slam_toolbox exited during startup")

    # 按固定文件是否存在核对恢复模式，检查对应证据及地图输出。
    async def _restore_native(self, prefix: Path) -> None:
        expected = "fixed" if prefix.with_suffix(".fixed").is_file() else "stock"
        request = self._io.deserialize_type.Request(filename=str(prefix))
        request.match_type = request.START_AT_FIRST_NODE
        # Compatible: Humble's DeserializePoseGraph response is empty. The
        # native callback writes this receipt only after loading the graph.
        await self._call(self._deserialize, request)
        mode = await asyncio.to_thread(prefix.with_suffix(".restored").read_text)
        if mode != expected:
            raise SlamError("native map restore did not match the stored checkpoint")
        if mode == "fixed":
            self.restored_fixed = await asyncio.to_thread(FixedCapture.read, prefix)
            self.cell_owner = self.restored_fixed.fixed.format_version == 3
        else:
            await self._map_seen.wait()
            if not self.alive or self.latest is None:
                raise SlamError("SLAM did not render the restored stock graph")
        if not self.alive:
            raise SlamError("slam_toolbox exited during restore")

    # 解析原生事件，区分日志状态、单元归属和扫描证据并转交事件循环。
    def _receive_fixed(self, message: String) -> None:
        try:
            event = json.loads(message.data)
            if event.get("kind") in ("journal_processed", "journal_failed"):
                owner = event.get("journal_owner_id")
                if isinstance(owner, str) and type(event.get("journal_poisoned")) is bool:
                    self._io.loop.call_soon_threadsafe(
                        self._journal_status,
                        owner,
                        event["journal_poisoned"] or event["kind"] == "journal_failed",
                    )
                    if type(event.get("cell_owner")) is bool:
                        self._io.loop.call_soon_threadsafe(self._store_owner, event["cell_owner"])
                return
            if event.get("kind") != "scan":
                return
            # //Compatible: pre-cell native owners omit this field and retain stock behaviour.
            owner = event.get("cell_owner", False)
            if type(owner) is not bool:
                return
            self._io.loop.call_soon_threadsafe(self._store_owner, owner)
            if event.get("fixed") is not True:
                return
            identity = (
                event["reference_generation"],
                event["graph_sequence"],
                # //Compatible: older native owners only publish the running watermark.
                event.get("persistent_revision", event["evidence_revision"]),
            )
            if (
                not isinstance(identity[0], str)
                or not identity[0]
                or type(identity[1]) is not int
                or identity[1] <= 0
                or type(identity[2]) is not int
                or identity[2] < 0
            ):
                return
        except (ValueError, KeyError, AttributeError, TypeError):
            return
        self._io.loop.call_soon_threadsafe(self._store_fixed, identity)

    # 从结果消息提取请求编号，仅为当前命令安排唤醒。
    def _receive_result(self, message: String) -> None:
        try:
            result = json.loads(message.data)
            request_id = result.get("request_id")
        except (ValueError, AttributeError):
            return

        # 在事件循环中再次核对请求编号以排除迟到回执。
        def wake() -> None:
            if request_id == self._request_id:
                self._result_event.set()

        self._io.loop.call_soon_threadsafe(wake)

    # 为恢复命令选择协议版本和唯一编号，限时交换并在结束时清除请求标识。
    async def _journal_command(self, op: str, fields: dict) -> dict:
        request_id = uuid4().hex
        command = self._io.string_type(
            data=json.dumps(
                dict(
                    version=2
                    if op == "qualify_handoff" or (op == "start_live" and fields.get("through"))
                    else 1,
                    request_id=request_id,
                    op=op,
                    **fields,
                ),
                separators=(",", ":"),
                allow_nan=False,
            )
        )
        self._request_id = request_id
        self._result_event.clear()

        # 等待订阅就绪后发布，轮询状态并按原编号重发，核对成功回执与当前状态。
        async def exchange():
            poll_timeout = min(1.0, self.service_timeout / 4)
            while self.alive:
                if self._state.service_is_ready() and self._command.get_subscription_count():
                    self._command.publish(command)
                    break
                await asyncio.sleep(0.05)
            while self.alive:
                try:
                    await asyncio.wait_for(self._result_event.wait(), min(0.25, poll_timeout))
                except asyncio.TimeoutError:
                    pass
                self._result_event.clear()
                try:
                    reply = await self._service_reply(
                        self._state, self._io.trigger_type.Request(), poll_timeout
                    )
                except asyncio.TimeoutError:
                    # A lost read-only reply requires another state query.
                    continue
                if not reply.success:
                    raise SlamError("native recovery state query failed")
                state = json.loads(reply.message)
                if not isinstance(state, dict):
                    raise SlamError("invalid native recovery state")
                result = state.get("last_result")
                if not isinstance(result, dict) or result.get("request_id") != request_id:
                    self._command.publish(command)  # Native deduplicates the identical ID and body.
                    continue
                if result.get("success") is not True:
                    raise SlamError(f"native {op} rejected: {result.get('error')}")
                current = dict(state, last_result=None)
                if current != result.get("state"):
                    raise SlamError("native state changed after the recovery acknowledgement")
                if op == "qualify_handoff" and current.get("handoff_id") != request_id:
                    raise SlamError("native handoff receipt does not identify its witness request")
                return current
            raise SlamError("native owner exited during recovery")

        try:
            return await asyncio.wait_for(exchange(), self.service_timeout)
        except asyncio.TimeoutError as exc:
            raise SlamError(f"could not authenticate native {op} completion") from exc
        finally:
            self._request_id = None

    # 暂停实时转发，验证恢复材料和尾部长度，分批回放并核实交接后恢复实时输入。
    async def resume_journal(
        self,
        map_id: str,
        generation: int,
        prefix: Path | None,
        cut: NativeJournalCut | None,
        last_record: bytes | None,
        batches: tuple[tuple[JournalRecord, ...], ...],
    ) -> None:
        self._forwarding = False
        self._recovering_pose = True
        if (cut is None) != (prefix is None) or (cut is not None and cut.runtime is None):
            raise SlamError("complete native restore requires its runtime member")
        through = cut.watermark if cut else 0
        owner = cut.owner_id if cut else None
        reference = json.loads(cut.receipt)["reference_generation"] if cut else None
        if batches and batches[-1][-1].sequence - through > 4096:
            raise SlamError("native replay tail exceeds its bounded capacity")

        # 逐项检查恢复阶段、地图代次、流身份和三个计数器是否到达预期位置。
        def verify(state, mode, frontier, stream, ref):
            counters = [state.get(k) for k in ("assigned", "completed", "acked")]
            actual_owner = state.get("owner_id")
            if (
                state.get("mode") != mode
                or type(state.get("version")) is not int
                or state.get("version") != 1
                or state.get("cell_owner") is not True
                or state.get("poisoned") is not False
                or state.get("map_id") != map_id
                or type(state.get("content_generation")) is not int
                or state["content_generation"] != generation
                or any(type(n) is not int or n != frontier for n in counters)
                or not isinstance(actual_owner, str)
                or str(UUID(actual_owner)) != actual_owner
                or (stream is not None and actual_owner != stream)
                or (ref is not None and state.get("reference_generation") != ref)
            ):
                raise SlamError("native recovery map, stream, phase or source frontier differs")

        state = await self._journal_command(
            "restore",
            dict(
                map_id=map_id,
                content_generation=generation,
                prefix=str(prefix) if prefix else "",
                terminal_sha256=sha256(last_record).hexdigest() if cut and last_record else "",
                cut=json.loads(cut.receipt) if cut else None,
            ),
        )
        verify(state, "replay", through, owner, reference)
        if prefix is not None:
            restored = await asyncio.to_thread(FixedCapture.read, prefix)
            if prefix.with_suffix(".restored").read_bytes() != b"fixed":
                raise SlamError("missing native fixed restore completion marker")
            hashes = prefix.with_suffix(".fixed-proof").read_bytes()
            verified = NativeJournalCut.decode(cut.receipt, restored.fixed, hashes[-32:])
            await asyncio.to_thread(verified.runtime.read, prefix.with_suffix(".runtime"))
            if restored.fixed.format_version != 3:
                raise SlamError("private journal restore requires a five-state cut")
            self.restored_fixed = restored
        for records in batches:
            proof = sha256()
            encoded = []
            for record in records:
                meta = observation_metadata(record.payload, record.sequence)
                if owner is None:
                    owner, reference = meta.get("owner_id"), meta.get("reference_generation")
                    if (
                        not isinstance(owner, str)
                        or str(UUID(owner)) != owner
                        or not isinstance(reference, str)
                        or not reference
                    ):
                        raise SlamError(
                            "missing persistent stream or reference in first replay record"
                        )
                if (
                    not isinstance(meta.get("evidence_epoch_id"), str)
                    or not meta["evidence_epoch_id"]
                    or meta.get("map_id") != map_id
                    or type(meta.get("content_generation")) is not int
                    or meta["content_generation"] != generation
                    or meta.get("owner_id") != owner
                    or meta.get("reference_generation") != reference
                    or type(meta.get("fixed_status")) is not int
                    or meta["fixed_status"] != 0
                    or meta.get("legacy") is not False
                    or meta.get("error") != ""
                ):
                    raise SlamError(
                        "existing journal tail requires native replay of a verified v2 stream"
                    )
                proof.update(pack("<QI", record.sequence, len(record.payload)))
                proof.update(record.payload)
                encoded.append(dict(sequence=record.sequence, payload_hex=record.payload.hex()))
            state = await self._journal_command(
                "replay", dict(records=encoded, batch_sha256=proof.hexdigest())
            )
            through = records[-1].sequence
            verify(state, "replay", through, owner, reference)
            last_record = records[-1].payload
        owner = owner or state["owner_id"]
        handoff_id = None
        witnessed_display = None
        if through:
            if last_record is None:
                raise SlamError("missing terminal source for live continuation")

            # 提交静止交接见证，保留核实后的显示位姿和交接编号。
            async def qualify(witnesses, stamp, physical_base):
                nonlocal handoff_id, witnessed_display
                state = await self._journal_command(
                    "qualify_handoff",
                    dict(
                        through=through,
                        map_id=map_id,
                        content_generation=generation,
                        owner_id=owner,
                        reference_generation=reference,
                        terminal_hex=last_record.hex(),
                        witnesses=witnesses,
                    ),
                )
                verify(state, "replay", through, owner, reference)
                pose = state.get("map_from_odom")
                if (
                    state.get("handoff_stamp_ns") != stamp
                    or not isinstance(pose, list)
                    or len(pose) != 3
                    or not all(type(x) in (int, float) and isfinite(x) for x in pose)
                ):
                    raise SlamError("native witness pose or time differs")
                anchor = RobotPosePayload(x=pose[0], y=pose[1], yaw=pose[2])
                witnessed_display = anchor, _map_pose(anchor, physical_base)
                handoff_id = state["handoff_id"]

            # Only this private owner can receive the passive scan witnesses before activation.
            if getattr(self._io, "_qualify_recovery", None) is not None:
                raise SlamError("another owner is already qualifying this lidar stream")
            self._io._qualify_recovery = qualify
            try:
                self._live_after_ns = await self._io.confirm_continuation(last_record, through)
            finally:
                self._io._qualify_recovery = None
        self.require_clean_journal()
        # With an empty new generation there is no historical position to resume.
        state = await self._journal_command(
            "start_live",
            dict(through=through, basis="continuous_odom_same_position", handoff_id=handoff_id),
        )
        verify(state, "live", through, owner, reference)
        if handoff_id is not None and state.get("active_handoff") != handoff_id:
            raise SlamError("activated bridge differs from the witnessed request")
        self.cell_owner = True
        self.journal_owner = owner
        self._journal_identity = (map_id, generation)
        if witnessed_display is not None:
            self._map_from_odom, pose = witnessed_display
            self._sdk_pose = None
            self.observation = MappedObservation(self._source_id, pose)
        if through:
            meta = observation_metadata(last_record, through)
            if meta.get("persistent_after", 0) > 0:
                self.fixed_hint = (reference, meta["graph_after"], meta["persistent_after"])
        self._recovering_pose = False
        self._forwarding = True

    # 跟踪日志所有者并锁存异常状态，通知保存循环处理。
    def _journal_status(self, owner: str, poisoned: bool) -> None:
        if not self.alive:
            return
        if self.journal_owner is None:
            self.journal_owner = owner
        if (poisoned or owner != self.journal_owner) and not self.journal_poisoned:
            self.journal_poisoned = True
            self._changed()

    # 从会话配置取得服务调用时限。
    @property
    def service_timeout(self) -> float:
        return self._io.config.service_timeout

    # 日志已损坏或会话结束时阻止继续使用观测数据。
    def require_clean_journal(self) -> None:
        if self.journal_poisoned or not self.alive:
            raise SlamError("native observation stream is poisoned or closed")

    # 调用原生批次读取服务，解码并核对当前日志所有者。
    async def drain_observations(self) -> SealedObservations:
        reply = await self._call(self._drain, self._io.trigger_type.Request())
        if not reply.success:
            raise SlamError("native observation drain failed")
        batch = await asyncio.to_thread(SealedObservations.decode, reply.message)
        self._journal_status(batch.owner, batch.poisoned)
        if batch.records and self._journal_identity != batch.content_identity:
            self._journal_status(batch.owner, True)
            raise SlamError("drained records belong to another map generation")
        if batch.owner != self.journal_owner:
            raise SlamError("sealed batch belongs to a different owner")
        return batch

    # 向原生端发布已持久化批次的末序号。
    def acknowledge_observations(self, last: int) -> None:
        self._ack.publish(self._io.ack_type(data=last))

    # 在会话存活时更新固定证据标识并按变化通知保存循环。
    def _store_fixed(self, identity: tuple[str, int, int]) -> None:
        if self.alive:
            previous = self.fixed_hint
            if previous is not None and previous[0] == identity[0] and previous[1:] >= identity[1:]:
                return
            self.fixed_hint = identity
            # //Compatible: historical owners still coalesce later saves on SDK map events.
            if previous is None or self.cell_owner is True:
                self._changed()

    # 更新单元归属，确认使用常规栅格且已有地图时唤醒保存。
    def _store_owner(self, cell_owner: bool) -> None:
        if self.alive:
            previous = self.cell_owner
            self.cell_owner = cell_owner
            if previous is None and cell_owner is False and self.latest is not None:
                self._changed()

    # 等待子进程退出，通知未完成的冻结请求和地图等待者。
    async def _watch_exit(self) -> None:
        await self._process.wait()
        if self.pending_serialization is not None and not self.pending_serialization.done():
            self.pending_serialization.set_exception(SlamError("SLAM exited during capture"))
        self._map_seen.set()
        self._changed()

    # 校验地图坐标系与栅格尺寸后将地图交给事件循环。
    def _receive(self, message: OccupancyGrid) -> None:
        if (
            message.header.frame_id == self._io.config.map_frame
            and message.info.width
            and message.info.height
        ):
            self._io.loop.call_soon_threadsafe(self._store_grid, message)

    # 筛选符合地图坐标系及尺寸要求的稳定显示帧。
    def _receive_stable(self, message: OccupancyGrid) -> None:
        if (
            message.header.frame_id == self._io.config.map_frame
            and message.info.width
            and message.info.height
        ):
            self._io.loop.call_soon_threadsafe(self._store_stable, message)

    # 保存活动会话的稳定栅格并通知显示刷新。
    def _store_stable(self, message: OccupancyGrid) -> None:
        if self.alive:
            self.stable_grid = message
            if self.display_changed is not None:
                self.display_changed()

    # 解码私有单元字节帧，丢弃无效数据并异步提交有效帧。
    def _receive_cells(self, message) -> None:
        try:
            display = decode_cell_display(memoryview(message.data).tobytes())
        except (TypeError, ValueError):
            return
        self._io.loop.call_soon_threadsafe(self._store_cells, display)

    # 过滤失效会话和非单元后端，更新单元预览并通知显示端。
    def _store_cells(self, display: CellDisplay) -> None:
        if not self.alive or self.cell_owner is False:
            return
        previous = self.stable_grid
        if isinstance(previous, CellDisplay) and (display.graph_sequence, display.revision) <= (
            previous.graph_sequence,
            previous.revision,
        ):
            return
        self.cell_owner = True
        self.stable_grid = display
        if self.display_changed is not None:
            self.display_changed()

    # 缓存最新地图并唤醒等待者，常规后端同时触发保存。
    def _store_grid(self, message: OccupancyGrid) -> None:
        if self.alive:
            self.latest = message
            self._map_seen.set()
            if self.cell_owner is False:
                self._changed()

    # 按恢复时间边界筛选实时扫描，记录显示样本并在允许时转发。
    def forward_scan(self, message: LaserScan) -> None:
        if self.alive:
            if self._forwarding and self._live_after_ns is not None:
                if _stamp_ns(message.header.stamp) <= self._live_after_ns:
                    return
            sequence = self._scan.sequence + 1 if self._scan is not None else 1
            self._scan = ReceivedScan(sequence, monotonic(), message)
            if self._forwarding:
                self._publisher.publish(message)

    # 只接收存活会话中符合地图帧和恢复时间边界的实时位姿。
    def _receive_pose(self, message: PoseWithCovarianceStamped) -> None:
        if (
            self.alive
            and not self._recovering_pose
            and message.header.frame_id == self._io.config.map_frame
            and (
                self._live_after_ns is None or _stamp_ns(message.header.stamp) > self._live_after_ns
            )
        ):
            self._sdk_pose = message

    # 刷新定位锚点，用同一车体位姿生成地图标记和雷达叠加层。
    def update_observation(self) -> None:
        """Draw the latest scan from the same pose used for the map marker."""
        try:
            self._update_anchor()
            anchor = self._map_from_odom
            previous = self.observation
            if anchor is None or previous is None:
                return

            config = self._io.config
            base = self._io.latest_transform(config.odom_frame, config.base_frame)
            pose = _map_pose(anchor, base) if base is not None else previous.pose
            scan = self._display_scan(pose, previous)
            if pose != previous.pose or scan is not previous.scan:
                self.observation = MappedObservation(self._source_id, pose, scan)
        except ValueError:
            # Malformed geometry must not bring down the SDK executor.
            return

    # 排除过期扫描并查询安装变换，将有效预览点投影到地图。
    def _display_scan(
        self, pose: RobotPosePayload, previous: MappedObservation
    ) -> MappedScan | None:
        sample = self._scan
        if sample is None or monotonic() - sample.sampled_at >= LIDAR_DISPLAY_SECONDS:
            return None
        scan = previous.scan
        if scan is not None and scan.sequence == sample.sequence and pose == previous.pose:
            return scan
        laser = self._io.latest_transform(
            self._io.config.base_frame, sample.message.header.frame_id
        )
        if laser is None:
            return None
        hits, points = scan_preview(sample.message)
        return MappedScan(
            sample.sequence, sample.sampled_at, hits, _project_scan_points(points, pose, laser)
        )

    # 将 SDK 位姿与同时间的里程计变换配对更新锚点，必要时先提供初始位姿。
    def _update_anchor(self) -> None:
        message = self._sdk_pose
        if message is None:
            return
        base = self._io.odom_transform(self._io.config.base_frame, message.header.stamp)
        if base is None:
            return
        self._sdk_pose = None
        slam_pose = _pose(message.pose.pose.position, message.pose.pose.orientation)
        odom_pose = _pose(base.translation, base.rotation)
        self._map_from_odom = _map_from_odom(slam_pose, odom_pose)
        # Keep an existing scan's sampling identity and deadline during correction updates.
        if self.observation is None:
            self.observation = MappedObservation(self._source_id, slam_pose)

    # 检查服务可用性并发起 ROS 请求，将结果桥接到事件循环的 Future。
    def _service_result(self, client, request, *, require_response=False):
        if not self.alive or not client.service_is_ready():
            raise SlamError("slam_toolbox service is unavailable")
        result = self._io.loop.create_future()
        pending = client.call_async(request)

        # 在 ROS 回调线程收到完成通知后调度线程安全的结果交付。
        def completed(future) -> None:
            # 忽略已完成请求，按是否要求实际响应处理取消、结果和异常。
            def deliver() -> None:
                if not result.done():
                    if require_response and future.cancelled():
                        return
                    error = future.exception()
                    if error is None:
                        result.set_result(future.result())
                    elif not require_response:
                        result.set_exception(error)
                    # A client-side error cannot prove the SDK has stopped writing.
                    # When a response is required, only child exit can release this slot.

            self._io.loop.call_soon_threadsafe(deliver)

        pending.add_done_callback(completed)
        return result, pending

    # 限时等待服务回复，无论结果如何都移除待处理请求。
    async def _service_reply(self, client, request, timeout):
        result, pending = self._service_result(client, request)
        try:
            return await asyncio.wait_for(result, timeout)
        finally:
            client.remove_pending_request(pending)

    # 使用配置时限调用服务，将超时转换为 SLAM 业务错误。
    async def _call(self, client, request):
        try:
            return await self._service_reply(client, request, self.service_timeout)
        except asyncio.TimeoutError as exc:
            raise SlamError("slam_toolbox service timed out") from exc

    # 单元后端直接冻结，其余后端暂停输入后保存图和配套栅格，无法恢复时关闭会话。
    async def checkpoint(self, prefix: Path) -> OccupancyGrid | FixedCapture:
        """Capture the selected SDK graph and its paired raster."""
        if self._io.native and self.cell_owner is True:
            return await self._cell_checkpoint(prefix)
        # //Compatible: stock and historical fixed owners use the paused SDK cut.
        self._forwarding = False
        resumed = False
        try:
            # The private SDK Pause service toggles its state. On an ambiguous response,
            # leave this session stopped so a later activation restores the last commit.
            if not (await self._call(self._pause, self._io.pause_type.Request())).status:
                raise SlamError("slam_toolbox refused to pause")
            request = self._io.serialize_type.Request(filename=str(prefix))
            try:
                reply = await self._call(self._serialize, request)
                if reply.result != reply.RESULT_SUCCESS:
                    raise SlamError("slam_toolbox could not serialize the pose graph")
                if self._io.native and any(
                    prefix.with_suffix(suffix).exists()
                    for suffix in (".fixed", ".fixed-proof", ".fixed-grid")
                ):
                    captured = await asyncio.to_thread(FixedCapture.read, prefix)
                elif (
                    self.cell_owner is not False
                    or self.fixed_hint is not None
                    or self.restored_fixed is not None
                ):
                    raise SlamError("SLAM did not emit a fixed cut receipt")
                else:
                    for _ in range(2):
                        self._map_seen.clear()
                        try:
                            await asyncio.wait_for(
                                self._map_seen.wait(), self._io.config.service_timeout
                            )
                        except asyncio.TimeoutError as exc:
                            raise SlamError("slam_toolbox did not render its saved graph") from exc
                        if not self.alive:
                            raise SlamError("slam_toolbox exited during checkpoint")
                    if self.latest is None:
                        raise SlamError("slam_toolbox produced no raster for the checkpoint")
                    captured = self.latest
            finally:
                resumed = (await self._call(self._pause, self._io.pause_type.Request())).status
                if not resumed:
                    raise SlamError("slam_toolbox refused to resume")
        finally:
            if resumed:
                self._forwarding = True
            else:
                await self.close()
        return captured

    # 排除并发冻结，限时等待序列化并验证第三版证明和日志状态。
    async def _cell_checkpoint(self, prefix: Path) -> FixedCapture:
        # OwnerGate serializes both the TF scan callback and the complete v3 capture.
        if self.fixed_hint is None and self.restored_fixed is None:
            raise SlamError("SLAM has not published a durable cell cut")
        if self.pending_serialization is not None:
            raise SlamError("a native capture is still in progress")
        request = self._io.serialize_type.Request(filename=str(prefix))
        result, pending = self._service_result(self._serialize, request, require_response=True)
        self.pending_serialization = result

        # 收到最终响应后释放序列化名额并唤醒保存循环，迟到响应不发布检查点。
        def settled(future):
            self._serialize.remove_pending_request(pending)
            self.pending_serialization = None
            # A timeout abandons this capture. A late reply only releases its
            # slot; the mapping writer alone can publish a successfully awaited cut.
            future.exception()
            self._changed()

        result.add_done_callback(settled)
        done, _ = await asyncio.wait((result,), timeout=self._io.config.service_timeout)
        if not done:
            raise SlamError("native capture timed out")
        reply = result.result()
        if reply.result != reply.RESULT_SUCCESS:
            raise SlamError("slam_toolbox could not serialize the pose graph")
        if not prefix.with_suffix(".fixed-proof").is_file():
            raise SlamError("SLAM did not emit a fixed cut receipt")
        captured = await asyncio.to_thread(FixedCapture.read, prefix, journal=True)
        self.require_clean_journal()
        if captured.fixed.format_version != 3:
            raise SlamError("cell owner emitted a non-v3 cut")
        return captured

    # 幂等关闭会话，停止并回收进程，释放服务客户端、订阅及发布器。
    async def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._process is not None and self._process.returncode is None:
            with suppress(ProcessLookupError):
                self._process.terminate()
            try:
                await asyncio.wait_for(self._process.wait(), 3.0)
            except asyncio.TimeoutError:
                with suppress(ProcessLookupError):
                    self._process.kill()
                await self._process.wait()
        if self._watch is not None:
            await self._watch
        node = self._io.node
        node.destroy_client(self._serialize)
        node.destroy_client(self._pause)
        if self._drain is not None:
            node.destroy_publisher(self._command)
            node.destroy_client(self._state)
            node.destroy_subscription(self._result_subscription)
            node.destroy_client(self._drain)
            node.destroy_publisher(self._ack)
        if self._deserialize is not None:
            node.destroy_client(self._deserialize)
        if self._fixed_subscription is not None:
            node.destroy_subscription(self._fixed_subscription)
        if self._stable_subscription is not None:
            node.destroy_subscription(self._stable_subscription)
        if self._cell_subscription is not None:
            node.destroy_subscription(self._cell_subscription)
        node.destroy_subscription(self._subscription)
        node.destroy_subscription(self._pose_subscription)
        node.destroy_publisher(self._publisher)
