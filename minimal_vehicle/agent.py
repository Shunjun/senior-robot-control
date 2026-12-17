"""WebSocket connection lifecycle and command dispatch for the independent vehicle."""

import argparse
import asyncio
import json
import logging
import os
import signal
import sqlite3
import time
from collections.abc import Callable
from contextlib import suppress
from pathlib import Path
from uuid import uuid4

from pydantic import ValidationError
from senior_contracts.settings import DrivingValues
from senior_contracts.snapshot import SnapshotEnvelope, VehicleDimensions
from senior_contracts.transport import HeartbeatReply, HeartbeatRequest
from senior_contracts.wire import (
    DEVICE_REVOKED_CLOSE_CODE,
    HEARTBEAT_WINDOW_SECONDS,
    MAX_MESSAGE_BYTES,
    VideoEnvelope,
    serialize_envelope,
)
from vehicle_manager.media.signaling import VideoSignaling
from vehicle_manager.media.stream import VideoSession
from websockets.asyncio.client import ClientConnection, connect
from websockets.exceptions import ConnectionClosed, InvalidHandshake, InvalidStatus

from minimal_vehicle.drive import Drive
from minimal_vehicle.driving_settings import DrivingSettings, drive_config
from minimal_vehicle.mapping import Mapping
from minimal_vehicle.performance import Performance
from minimal_vehicle.protocol import ControlSession, DeferredReply, InvalidFrame
from minimal_vehicle.ros_io import RosIO, ScanSectors
from minimal_vehicle.slam_io import SlamConfig, SlamIO
from minimal_vehicle.telemetry import Telemetry

LOGGER = logging.getLogger(__name__)
HEARTBEAT_INTERVAL_SECONDS = 1.0
MAP_SNAPSHOT_INTERVAL_SECONDS = 0.1
INITIAL_RETRY_SECONDS = 1.0
MAX_RETRY_SECONDS = 16.0
OPEN_TIMEOUT_SECONDS = 5.0


class AuthenticationError(Exception):
    """The cloud rejected or revoked the device token."""


class Agent:
    """Connect to the existing agent endpoint and retry transient network failures."""

    def __init__(
        self,
        url: str,
        robot_id: str,
        token: str,
        drive: Drive,
        *,
        telemetry: Telemetry | None = None,
        settings: DrivingSettings | None = None,
        mapping: Mapping | None = None,
        performance: Performance | None = None,
        vehicle_dimensions: VehicleDimensions | None = None,
        navigation=None,
        make_video: Callable[[], VideoSession | None] | None = None,
    ) -> None:
        if not robot_id or len(robot_id) > 128 or not token:
            raise ValueError("a valid robot ID and a device token are required")
        self.url = url
        self.robot_id = robot_id
        self._token = token
        self.drive = drive
        self._navigation = navigation
        self._telemetry = telemetry
        self._settings = settings
        self._mapping = mapping
        self._performance = performance
        self._vehicle_dimensions = vehicle_dimensions
        self._make_video = make_video
        self._reply_tasks: set[asyncio.Task[None]] = set()
        self._video_cleanups: set[asyncio.Task[None]] = set()

    async def run(self) -> None:
        """Keep one agent connection active until cancelled or authentication fails."""
        try:
            await self._reconnect()
        finally:
            # An admitted update can already be committing when the transport closes.
            await asyncio.gather(*self._reply_tasks, return_exceptions=True)
            if self._video_cleanups:
                await asyncio.wait(self._video_cleanups)

    async def _reconnect(self) -> None:
        delay = INITIAL_RETRY_SECONDS
        while True:
            paired = asyncio.Event()
            try:
                # //Compatible: cloud authenticates this header and assigns the socket epoch.
                async with connect(
                    self.url,
                    additional_headers={"Authorization": f"Bearer {self._token}"},
                    open_timeout=OPEN_TIMEOUT_SECONDS,
                    close_timeout=1.0,
                    max_size=MAX_MESSAGE_BYTES,
                    ping_interval=None,
                    proxy=None,
                ) as socket:
                    await self._connected(socket, paired)
                    if socket.close_code == DEVICE_REVOKED_CLOSE_CODE:
                        raise AuthenticationError("device token revoked")
            except InvalidStatus as exc:
                if exc.response.status_code in (401, 403):
                    raise AuthenticationError("device token rejected") from None
                LOGGER.warning("Agent handshake returned HTTP %s", exc.response.status_code)
            except (OSError, asyncio.TimeoutError, InvalidHandshake) as exc:
                LOGGER.warning("Agent connection failed (%s)", type(exc).__name__)
            if paired.is_set():
                delay = INITIAL_RETRY_SECONDS
            await asyncio.sleep(delay)
            delay = min(delay * 2, MAX_RETRY_SECONDS)

    async def _connected(self, socket: ClientConnection, paired: asyncio.Event) -> None:
        # //Compatible: the epoch lives in the upgrade response header.
        if socket.response is None:
            raise InvalidHandshake("missing agent handshake response")
        epoch_values = socket.response.headers.get_all("x-connection-epoch")
        if (
            len(epoch_values) != 1
            or not epoch_values[0].isascii()
            or not epoch_values[0].isdecimal()
        ):
            raise InvalidHandshake("invalid connection epoch")
        epoch = int(epoch_values[0])
        if epoch < 1:
            raise InvalidHandshake("invalid connection epoch")

        async def send_video(frame: VideoEnvelope) -> None:
            await socket.send(serialize_envelope(frame).decode())

        video = VideoSignaling(
            self.robot_id,
            epoch,
            send=send_video,
            make_session=self._make_video or (lambda: None),
            queue_factory=lambda _name, limit: asyncio.Queue(limit),
        )
        control = ControlSession(
            self.robot_id,
            epoch,
            self.drive,
            navigation=self._navigation,
            telemetry=self._telemetry,
            settings=self._settings,
            mapping=self._mapping,
            performance=self._performance,
            vehicle_dimensions=self._vehicle_dimensions,
            submit_video=video.submit,
        )
        loop = asyncio.get_running_loop()
        deadline = loop.time() + HEARTBEAT_WINDOW_SECONDS
        pending: dict[str, tuple[float, float]] = {}

        async def send_deferred(reply: DeferredReply) -> None:
            try:
                for message in await reply:
                    await socket.send(serialize_envelope(message).decode())
            except ConnectionClosed:
                pass

        def reply_finished(task: asyncio.Task[None]) -> None:
            self._reply_tasks.discard(task)
            if not task.cancelled() and (error := task.exception()) is not None:
                LOGGER.error("Deferred request failed", exc_info=error)

        async def send_snapshot(snapshot: SnapshotEnvelope) -> bool:
            try:
                text = serialize_envelope(snapshot).decode()
            except Exception:
                LOGGER.warning("Vehicle snapshot encoding failed")
                return False
            await socket.send(text)
            return True

        async def send_reports() -> None:
            next_report = loop.time()
            next_snapshot_poll = next_report
            previous_scan = False
            poll_scan = self._mapping is not None or self._telemetry is not None
            while True:
                wake_at = min(next_report, next_snapshot_poll) if poll_scan else next_report
                await asyncio.sleep(max(0.0, wake_at - loop.time()))
                now = loop.time()
                if now >= deadline:
                    return
                heartbeat_due = now >= next_report
                if heartbeat_due:
                    for nonce, (sent_steady, _) in tuple(pending.items()):
                        if now - sent_steady >= HEARTBEAT_WINDOW_SECONDS:
                            del pending[nonce]
                    # //Compatible: preserve heartbeat-first ordering on the regular report tick.
                    heartbeat = HeartbeatRequest(
                        v=1,
                        type="heartbeat.request",
                        robot_id=self.robot_id,
                        connection_epoch=epoch,
                        nonce=uuid4().hex,
                        sent_at=time.time(),
                    )
                    pending[heartbeat.nonce] = (now, heartbeat.sent_at)
                    await socket.send(heartbeat.model_dump_json())
                    next_report = now + HEARTBEAT_INTERVAL_SECONDS
                if heartbeat_due or now >= next_snapshot_poll:
                    next_snapshot_poll = now + MAP_SNAPSHOT_INTERVAL_SECONDS
                    try:
                        has_scan = control.has_map_scan() or (
                            self._telemetry is not None and self._telemetry.has_recent_scan()
                        )
                    except Exception:
                        LOGGER.warning("Vehicle snapshot scan check failed")
                        continue
                    if heartbeat_due or has_scan or previous_scan:
                        snapshot = control.optional_snapshot()
                        # Retry clearing a previously sent scan until the report is sent.
                        if snapshot is not None and await send_snapshot(snapshot):
                            previous_scan = has_scan

        async def receive() -> None:
            nonlocal deadline
            async for raw in socket:
                if not isinstance(raw, str):
                    continue
                try:
                    heartbeat = HeartbeatReply.model_validate_json(raw)
                except ValidationError:
                    try:
                        replies = control.receive(raw)
                    except InvalidFrame:
                        LOGGER.debug("Ignored invalid agent frame")
                        continue
                    if isinstance(replies, bytes):
                        await socket.send(replies)
                    elif isinstance(replies, list):
                        for reply in replies:
                            if isinstance(reply, SnapshotEnvelope):
                                await send_snapshot(reply)
                            else:
                                await socket.send(serialize_envelope(reply).decode())
                    else:
                        # SDK operations and persistence run independently of
                        # transport and manual input.
                        task = asyncio.create_task(send_deferred(replies))
                        self._reply_tasks.add(task)
                        task.add_done_callback(reply_finished)
                    continue

                now = loop.time()
                sent = pending.get(heartbeat.nonce)
                if (
                    now < deadline
                    and sent is not None
                    and now - sent[0] < HEARTBEAT_WINDOW_SECONDS
                    and heartbeat.sent_at == sent[1]
                    and heartbeat.robot_id == self.robot_id
                    and heartbeat.connection_epoch == epoch
                ):
                    del pending[heartbeat.nonce]
                    deadline = now + HEARTBEAT_WINDOW_SECONDS
                    paired.set()

        async def watch_deadline() -> None:
            while (remaining := deadline - loop.time()) > 0:
                await asyncio.sleep(remaining)
            LOGGER.info("Agent heartbeat deadline reached")
            # The motion context closes when the transport actually closes.
            await socket.close(code=1000, reason="heartbeat deadline")

        tasks = [
            asyncio.create_task(send_reports()),
            asyncio.create_task(receive()),
            asyncio.create_task(watch_deadline()),
            asyncio.create_task(socket.wait_closed()),
        ]
        try:
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            if socket.close_code is None:
                await socket.close()
            for task in done:
                with suppress(ConnectionClosed):
                    task.result()
        finally:
            control.close()
            video.retire()

            cleanup = asyncio.create_task(video.close())
            self._video_cleanups.add(cleanup)
            cleanup.add_done_callback(self._video_cleanups.discard)
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)


async def run_vehicle(
    config: dict,
    url: str,
    robot_id: str,
    token: str,
    settings_path: Path,
    *,
    config_dir: Path | None = None,
    config_path: Path | None = None,
) -> None:
    """Run ROS IO and the WebSocket agent on one event loop."""
    from minimal_vehicle.database import Database, database_path
    from minimal_vehicle.media import VehicleVideo

    root_dir = config_dir or settings_path.parent
    database = Database(database_path(config, root_dir))
    dimensions = config.get("vehicle_dimensions")
    vehicle_dimensions = (
        VehicleDimensions.model_validate(dimensions) if dimensions is not None else None
    )
    driving = DrivingValues.model_validate(config["driving"])
    maximum = (
        DrivingValues.model_validate(config["driving_maximum"])
        if "driving_maximum" in config
        else None
    )
    sectors = ScanSectors(**config["scan_sectors"])
    chassis_required = "SENIOR_STARTUP_RUN" in os.environ
    ros = RosIO(
        scan_topic=config["scan_topic"],
        twist_topic=config["twist_topic"],
        odom_topic=config.get("odom_topic"),
        sectors=sectors,
        chassis_required=chassis_required,
    )
    slam = None
    mapping = None
    navigation = None
    startup = None
    nav2_action = None
    try:
        if os.environ.get("SENIOR_STARTUP_RUN"):
            startup = ros.observe_startup(config)
        drive = Drive(drive_config(driving), ros.publish, chassis_required=chassis_required)
        settings = DrivingSettings(
            database.path, driving, drive, robot_id=robot_id, maximum=maximum
        )
        if "mapping" in config:
            parameters = dict(config["mapping"])
            root = root_dir / parameters.pop("storage_path", ".mapping")
            root.mkdir(mode=0o700, exist_ok=True)
            slam = SlamIO(SlamConfig(**parameters))
            mapping = await Mapping.open(root, slam, database=database, robot_id=robot_id)
            if startup is not None:
                mapping.startup_inputs = startup.gate.fusion
        if mapping is not None:
            from minimal_vehicle.nav2 import Nav2Action
            from minimal_vehicle.navigation import Navigation

            nav2_action = Nav2Action(
                ros,
                drive,
                slam.config,
                dimensions=vehicle_dimensions,
                overlay=(root_dir / config["lidar_overlay"])
                if config.get("lidar_overlay")
                else None,
                defer_preflight=True,
            )
            navigation = Navigation(
                mapping,
                drive,
                nav2_action,
            )
        telemetry = Telemetry(slam.project_local_scan if slam is not None else None)
        performance = Performance()
        video = (
            VehicleVideo(robot_id)
            if config.get("kind") == "real" and config.get("camera_enabled", True) is not False
            else None
        )
        agent = Agent(
            url,
            robot_id,
            token,
            drive,
            navigation=navigation,
            telemetry=telemetry,
            settings=settings,
            mapping=mapping,
            performance=performance,
            vehicle_dimensions=vehicle_dimensions,
            make_video=video.session if video is not None else None,
        )
        ros_task = asyncio.create_task(
            ros.run(
                drive,
                telemetry,
                raw_witness=slam.raw_witness if slam else None,
                chassis_interrupted=navigation.chassis_interrupted if navigation else None,
                startup=startup,
            )
        )
        agent_task = asyncio.create_task(agent.run())
        tasks = (ros_task, agent_task, asyncio.create_task(performance.run()))

        mapping_started = False

        async def run_mapping():
            nonlocal mapping_started
            if startup is not None and mapping.ref is not None:
                await startup.gate.fusion.wait()
            mapping_started = True
            await mapping.run(initial_matching_complete=nav2_action.initial_matching_complete)

        mapping_task = asyncio.create_task(run_mapping()) if mapping is not None else None
        watched = set(tasks)
        if mapping_task is not None:
            watched.add(mapping_task)
        try:
            while True:
                done, _ = await asyncio.wait(watched, return_when=asyncio.FIRST_COMPLETED)
                if agent_task in done and isinstance(agent_task.exception(), AuthenticationError):
                    LOGGER.error("Cloud authentication failed; remote control is disabled")
                    watched.remove(agent_task)
                    done.remove(agent_task)
                if done:
                    for task in done:
                        task.result()
                    break
        finally:
            drive.stop()
            for task in tasks:
                task.cancel()
            try:
                await asyncio.gather(*tasks, return_exceptions=True)
            finally:
                if navigation is not None:
                    await navigation.close()
                if mapping is not None:
                    if not mapping_started:
                        mapping_task.cancel()
                    await mapping.close()
                    await asyncio.gather(mapping_task, return_exceptions=True)
    finally:
        if startup is not None:
            startup.close()
        if slam is not None and mapping is None:
            await slam.close()
        ros.close()


def main() -> None:
    """Load local configuration and start the ROS vehicle agent."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s %(message)s")
    try:
        config_path = args.config.resolve()
        config = json.loads(config_path.read_text(encoding="utf-8"))
        settings_path = config_path.parent / config.get(
            "driving_settings_path", config_path.name + ".driving.json"
        )
        if settings_path.resolve() == config_path:
            raise ValueError("driving_settings_path must differ from the vehicle configuration")
        token = os.environ.pop("SENIOR_VEHICLE_TOKEN")
        url = config["cloud_url"]
        robot_id = config["robot_id"]
    except (OSError, KeyError, ValueError, TypeError) as exc:
        parser.error(str(exc))

    async def run() -> None:
        loop = asyncio.get_running_loop()
        task = asyncio.current_task()
        loop.add_signal_handler(signal.SIGTERM, task.cancel)
        try:
            await run_vehicle(
                config,
                url,
                robot_id,
                token,
                settings_path,
                config_dir=config_path.parent,
                config_path=config_path,
            )
        finally:
            loop.remove_signal_handler(signal.SIGTERM)

    try:
        asyncio.run(run())
    except (KeyboardInterrupt, asyncio.CancelledError):
        pass
    except (
        AuthenticationError,
        ImportError,
        OSError,
        sqlite3.Error,
        KeyError,
        ValueError,
        TypeError,
    ) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
