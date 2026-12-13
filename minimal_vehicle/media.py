"""Construct and release an on-demand preview for the independent vehicle."""

import asyncio
import logging
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from importlib.util import find_spec

from vehicle_manager.media.stream import AiortcPeerFactory, CameraSource, VideoSession

from vehicle_core.image_frame import ImageFrame

LOGGER = logging.getLogger(__name__)
COLOR_TOPIC = "/camera/color/image_raw"


@dataclass(frozen=True)
class VehicleVideo:
    """Bind a preview to the robot already selected on an authenticated cloud socket."""

    robot_id: str
    role: str = "control"

    def session(self) -> VideoSession | None:
        if find_spec("aiortc") is None:
            LOGGER.warning("Vehicle video unavailable: install the video extra")
            return None
        try:
            from senior_sensor_ingress.ros_video import RosCameraSource
        except ImportError:
            LOGGER.warning("Vehicle video unavailable: ROS camera ingress import failed")
            return None
        source = RosCameraSource(COLOR_TOPIC, frame_factory=ImageFrame)
        factory = AiortcPeerFactory()
        return CameraPreview(
            robot_id=self.robot_id,
            viewer=self,
            source=source,
            factory=factory,
            close_source=source.close,
        )


class CameraPreview(VideoSession):
    """Release the session's DDS subscription and encoder worker with the peer."""

    def __init__(
        self,
        *,
        robot_id: str,
        viewer: VehicleVideo,
        source: CameraSource,
        factory: AiortcPeerFactory,
        close_source: Callable[[], Awaitable[None]],
    ) -> None:
        super().__init__(robot_id=robot_id, viewer=viewer, source=source, factory=factory)
        self._close_source = close_source
        self._close_factory = factory.close

    async def close(self) -> None:
        try:
            await super().close()
        finally:
            try:
                await self._close_source()
            finally:
                await asyncio.to_thread(self._close_factory)
