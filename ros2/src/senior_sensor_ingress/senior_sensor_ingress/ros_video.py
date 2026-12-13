"""On-demand ROS camera subscriber with one replaceable frame slot."""

import asyncio
import importlib
import logging
import threading
import time
from collections.abc import Callable
from typing import Any, Generic, Protocol, TypeVar


class CapturedFrame(Protocol):
    @property
    def stamp(self) -> float: ...


FrameT = TypeVar("FrameT", bound=CapturedFrame)

logger = logging.getLogger("senior_sensor_ingress.ros_video")


class RosCameraSource(Generic[FrameT]):
    def __init__(
        self,
        topic: str,
        *,
        frame_factory: Callable[..., FrameT],
        writer: tuple[str, str] | None = None,
    ) -> None:
        self._frame_factory = frame_factory
        self._topic = topic
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._latest: FrameT | None = None
        self._last_stamp = 0
        self._writer = writer
        self._progress_stamp = 0
        self._progress: tuple[int, float] | None = None

    def _receive(self, message: Any, node: Any, gid: bytes = b"") -> None:
        # //Compatible: ordinary video consumers may omit a recovery writer constraint.
        if self._writer is not None:
            endpoints = node.get_publishers_info_by_topic(self._topic)
            name, namespace = self._writer
            if (
                not gid
                or len(endpoints) != 1
                or endpoints[0].node_name != name
                or endpoints[0].node_namespace != namespace
                or bytes(endpoints[0].endpoint_gid) != gid
            ):
                return
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if stamp > self._progress_stamp:
            self._progress_stamp = stamp
            with self._lock:
                self._progress = (stamp, time.monotonic())
        width, height, step = message.width, message.height, message.step
        row = width * 3
        if (
            not 0 < width <= 640
            or not 0 < height <= 480
            or message.encoding not in {"rgb8", "bgr8"}
            or step < row
            or len(message.data) != step * height
        ):
            return
        received_at = time.time()
        now = node.get_clock().now().nanoseconds
        age = (now - stamp) / 1e9
        # A backward clock correction can put the last accepted stamp in the future.
        # Accept the fresh epoch once its own source-time check succeeds.
        if not 0 <= age <= 2.0 or stamp <= self._last_stamp <= now:
            return
        self._last_stamp = stamp
        data = bytes(message.data)
        if step != row:
            data = b"".join(data[start : start + row] for start in range(0, len(data), step))
        frame = self._frame_factory(received_at - age, width, height, message.encoding, data)
        with self._lock:
            self._latest = frame

    def _run(self) -> None:
        context = node = executor = None
        try:
            from senior_sensor_ingress.ros_lifecycle import MotionExecutor, with_dds_info

            rclpy = importlib.import_module("rclpy")
            context = importlib.import_module("rclpy.context").Context()
            rclpy.init(args=[], context=context)
            node = rclpy.create_node("senior_video_camera", context=context)
            qos_module = importlib.import_module("rclpy.qos")
            qos = qos_module.QoSProfile(
                depth=1,
                reliability=qos_module.ReliabilityPolicy.BEST_EFFORT,
                durability=qos_module.DurabilityPolicy.VOLATILE,
            )

            def receive(message: Any) -> None:
                self._receive(message, node)

            @with_dds_info
            def receive_owned(message: Any, info: dict[str, Any]) -> None:
                self._receive(message, node, bytes(info.get("publisher_gid", b"")))

            node.create_subscription(
                importlib.import_module("sensor_msgs.msg").Image,
                self._topic,
                receive if self._writer is None else receive_owned,
                qos,
            )
            executor = MotionExecutor(context=context)
            executor.add_node(node)
            while not self._stop.is_set():
                executor.spin_once(timeout_sec=0.1)
        except Exception:
            logger.warning("ROS video unavailable; control remains independent", exc_info=True)
        finally:
            try:
                if executor is not None:
                    executor.shutdown(timeout_sec=1.0)
            finally:
                try:
                    if node is not None:
                        node.destroy_node()
                finally:
                    if context is not None:
                        context.try_shutdown()
            with self._lock:
                self._latest = None

    def take_progress(self) -> tuple[int, float] | None:
        with self._lock:
            progress, self._progress = self._progress, None
            return progress

    async def next_frame(self, timeout: float) -> FrameT | None:
        if self._thread is None and not self._stop.is_set():
            self._thread = threading.Thread(target=self._run, name="ros-video", daemon=True)
            self._thread.start()
        deadline = asyncio.get_running_loop().time() + max(0, timeout)
        while not self._stop.is_set():
            with self._lock:
                frame, self._latest = self._latest, None
            if frame is not None and 0 <= time.time() - frame.stamp <= 2.0:
                return frame
            remaining = deadline - asyncio.get_running_loop().time()
            if remaining <= 0:
                break
            await asyncio.sleep(min(remaining, 0.025))
        return None

    async def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            await asyncio.to_thread(self._thread.join, 2.0)
            if self._thread.is_alive():
                logger.warning("ROS video subscriber has not finished shutting down")
        with self._lock:
            self._latest = None
