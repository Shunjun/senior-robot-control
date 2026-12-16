import asyncio
import json
import math
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace as Message
from unittest.mock import patch

import numpy as np
from senior_contracts.settings import DrivingValues
from senior_contracts.snapshot import PerformancePayload, VehicleDimensions
from senior_contracts.wire import serialize_envelope, validate_frame
from websockets.asyncio.server import serve

from minimal_vehicle.agent import Agent
from minimal_vehicle.drive import Drive, DriveConfig, Velocity
from minimal_vehicle.performance import Performance
from minimal_vehicle.protocol import ControlSession
from minimal_vehicle.ros_io import ScanSectors, observe_scan


def request(kind, payload, seq=1, *, epoch=5, generation=9):
    frame = dict(
        v=1,
        type=kind,
        robot_id="robot",
        session_id="browser",
        connection_epoch=epoch,
        request_id=f"envelope-{seq}",
        seq=seq,
        expires_at=1,
        payload=payload,
        controller_generation=generation,
    )
    return json.dumps(frame)


def header(frame):
    return Message(frame_id=frame, stamp=Message(sec=7, nanosec=654))


def odometry(linear_x=0.0):
    pose = Message(
        position=Message(x=3.5, y=-2, z=4),
        orientation=Message(x=0, y=0, z=math.sqrt(0.5), w=math.sqrt(0.5)),
    )
    twist = Message(twist=Message(linear=Message(x=linear_x)))
    return Message(
        header=header("odom"), child_frame_id="base_link", pose=Message(pose=pose), twist=twist
    )


def scan():
    ranges = [4.0] * 540
    ranges[11] = 0.30
    ranges[0] = 0.01
    return Message(
        header=header("laser"),
        angle_min=-0.11,
        angle_increment=math.tau / 540,
        range_min=0.08,
        range_max=5.0,
        ranges=ranges,
    )


class TelemetryTests(unittest.TestCase):
    def test_filtered_scan_keeps_external_distance_and_replaces_an_occluded_preview(self):
        from minimal_vehicle.telemetry import Telemetry

        telemetry = Telemetry()
        drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None)
        sectors = ScanSectors(0, 0.4, 0.4)
        message = scan()
        message.angle_min = -math.pi
        message.ranges = [math.inf] * 540
        message.ranges[0] = message.ranges[270] = math.nan
        message.ranges[271] = 0.4
        observe_scan(drive, telemetry, sectors, message)
        self.assertEqual((drive.front_m, drive.rear_m), (0.4, None))
        first = telemetry.snapshot().lidar
        self.assertEqual(len(first.points), 2)
        self.assertAlmostEqual(first.points[0], 0.4 * math.cos(math.tau / 540))
        message.ranges[271] = math.nan
        observe_scan(drive, telemetry, sectors, message)
        self.assertEqual((drive.front_m, drive.rear_m), (None, None))
        second = telemetry.snapshot().lidar
        self.assertEqual(second.sequence, first.sequence + 1)
        self.assertEqual(second.points, [])

    def test_snapshot_reports_signed_odometry_speed_without_a_map(self):
        from minimal_vehicle.telemetry import Telemetry

        telemetry = Telemetry()
        drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None)
        session = ControlSession("robot", 5, drive, telemetry=telemetry)

        def reported_speed():
            snapshot = validate_frame(serialize_envelope(session.snapshot()), "robot").payload
            self.assertIsNone(snapshot.map_ref)
            self.assertIsNone(snapshot.vehicle_ui.body_reference)
            return snapshot.vehicle_ui.wheel_linear_mps

        self.assertIsNone(reported_speed())
        drive.set_input(1, 0, "high")
        self.assertEqual(drive.velocity.linear, 1)
        telemetry.observe_odometry(odometry(0.23))
        self.assertEqual(reported_speed(), 0.23)
        telemetry.observe_odometry(odometry(-0.18))
        self.assertEqual(reported_speed(), -0.18)
        telemetry.observe_odometry(odometry())
        self.assertEqual(reported_speed(), 0.0)
        telemetry.observe_odometry(odometry(math.nan))
        self.assertIsNone(reported_speed())

    def test_missing_return_does_not_shift_other_preview_angles(self):
        from minimal_vehicle.telemetry import scan_preview

        message = scan()
        message.angle_min = -math.pi
        message.ranges = [4.0] * 540
        first_hits, first_points = scan_preview(message)
        self.assertEqual((first_hits, len(first_points)), (540, 180))
        self.assertAlmostEqual(first_points[0, 0], -4.0)

        message.ranges[0] = math.inf
        next_hits, next_points = scan_preview(message)
        self.assertEqual(next_hits, 539)
        self.assertFalse(np.array_equal(next_points[0], first_points[0]))
        np.testing.assert_array_equal(next_points[1:], first_points[1:])

        message.ranges[1] = message.ranges[-1] = math.inf
        empty_hits, empty_points = scan_preview(message)
        self.assertEqual(empty_hits, 537)
        np.testing.assert_array_equal(empty_points, first_points[1:])

    def test_independent_samples_keep_identity_and_deadline(self):
        from minimal_vehicle.telemetry import Telemetry

        telemetry = Telemetry()
        sectors = ScanSectors(0.02, 0.4, 0.4)
        drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None)
        dimensions = VehicleDimensions(length_m=0.62, width_m=0.54)
        session = ControlSession(
            "robot", 5, drive, telemetry=telemetry, vehicle_dimensions=dimensions
        )
        self.assertIsNone(session.snapshot().payload.local_observations)
        with patch("minimal_vehicle.telemetry.monotonic", return_value=10):
            telemetry.observe_odometry(odometry())
            first = session.snapshot().payload.local_observations
            self.assertIsNone(first.lidar)
            observe_scan(drive, telemetry, sectors, scan())
            full = validate_frame(serialize_envelope(session.snapshot()), "robot").payload
        self.assertIsNone(full.map_ref)
        self.assertFalse(full.localized)
        self.assertEqual(full.vehicle_dimensions, dimensions)
        stored = full.local_observations
        self.assertEqual(stored.odometry.frame, "odom")
        self.assertEqual(stored.odometry.child_frame, "base_link")
        self.assertEqual(stored.odometry.stamp_ns, "7000000654")
        self.assertAlmostEqual(stored.odometry.pose.yaw, math.pi / 2)
        self.assertEqual((stored.odometry.pose.x, stored.odometry.pose.y), (3.5, -2))
        self.assertEqual(stored.lidar.frame, "laser")
        self.assertEqual(stored.lidar.stamp_ns, "7000000654")
        self.assertEqual(len(stored.lidar.points), 360)
        self.assertAlmostEqual(stored.lidar.points[1], 4 * math.sin(-0.11 + math.tau / 540))
        self.assertNotEqual(stored.odometry.source_id, stored.lidar.source_id)
        self.assertEqual(stored.lidar.sampled_at, 10)
        self.assertEqual(stored.lidar.expires_at, 10.5)

        with patch("minimal_vehicle.telemetry.monotonic", return_value=10.25):
            with patch("minimal_vehicle.telemetry.scan_returns") as reuse:
                self.assertEqual(
                    session.snapshot().payload.local_observations.lidar.remaining_s, 0.25
                )
                reuse.assert_not_called()
        with patch("minimal_vehicle.telemetry.monotonic", return_value=100):
            reconnected = ControlSession("robot", 6, drive, telemetry=telemetry)
            repeated = validate_frame(
                serialize_envelope(reconnected.snapshot()), "robot"
            ).payload.local_observations
            for field in (
                "source_id",
                "sequence",
                "stamp_ns",
                "sampled_at",
                "expires_at",
                "points",
            ):
                self.assertEqual(getattr(repeated.lidar, field), getattr(stored.lidar, field))
            self.assertLess(repeated.lidar.remaining_s, 0.001)
            drive.set_input(1, 0, "high")
            self.assertAlmostEqual(drive.velocity.linear, 0.1)
            telemetry.observe_scan(scan())
            advanced = reconnected.snapshot().payload.local_observations
            self.assertEqual(advanced.lidar.sequence, 2)
            self.assertEqual(advanced.odometry.sequence, 1)

        lidar_only = Telemetry()
        lidar_only.observe_scan(scan())
        reading = ControlSession("robot", 5, drive, telemetry=lidar_only).snapshot().payload
        self.assertIsNone(reading.local_observations.odometry)
        self.assertEqual(reading.local_observations.lidar.frame, "laser")


class PerformanceTests(unittest.IsolatedAsyncioTestCase):
    async def test_failed_sample_clears_latest_and_next_cycle_recovers(self):
        performance = Performance()
        first = PerformancePayload(sequence=1, sampled_at=1, cpu_count=2, modules=[])
        recovered = first.model_copy(update={"sequence": 2, "sampled_at": 2})
        cycles = asyncio.Queue()
        advance = asyncio.Queue()

        async def sleep(seconds):
            self.assertEqual(seconds, 1.0)
            cycles.put_nowait(performance.latest)
            await advance.get()

        with (
            patch(
                "minimal_vehicle.performance.asyncio",
                Message(to_thread=asyncio.to_thread, sleep=sleep),
            ),
            patch.object(
                performance,
                "sample",
                side_effect=[first, ValueError("private proc input"), recovered],
            ),
            self.assertLogs("minimal_vehicle.performance", level="WARNING") as logs,
        ):
            task = asyncio.create_task(performance.run())
            try:
                for expected in (first, None, recovered):
                    self.assertIs(await asyncio.wait_for(cycles.get(), 2), expected)
                    if expected is not recovered:
                        advance.put_nowait(None)
            finally:
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
        self.assertEqual(len(logs.output), 1)
        self.assertNotIn("private proc input", "\n".join(logs.output))


class SettingsTests(unittest.IsolatedAsyncioTestCase):
    async def test_saved_version_advances_and_restart_reads_latest_with_sql_cas(self):
        from minimal_vehicle.database import Database
        from minimal_vehicle.driving_settings import (
            DrivingSettings,
            SavedDriving,
            VersionConflict,
            insert_driving,
        )

        defaults = DrivingValues(
            low_linear_mps=0.4,
            high_linear_mps=1,
            low_angular_rps=0.5,
            high_angular_rps=1.5,
            reverse_linear_mps=0.3,
        )
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            database = Database(root / "vehicle.sqlite3")
            with database.connect(write=True) as db:
                insert_driving(db, "robot", SavedDriving(version=12, driving=defaults))
            drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda value: None)
            settings = DrivingSettings(database.path, defaults, drive, robot_id="robot")
            stale = DrivingSettings(database.path, defaults, drive, robot_id="robot")
            values = defaults.model_copy(update={"high_linear_mps": 0.8})
            session = ControlSession("robot", 5, drive, settings=settings)
            (reply,) = await session.receive(
                request(
                    "settings.apply",
                    {
                        "group": "driving",
                        "request_id": "new",
                        "expected_version": 12,
                        "values": values.model_dump(),
                    },
                )
            )
            self.assertTrue(reply.payload.ok)
            with self.assertRaises(VersionConflict):
                stale._write(SavedDriving(version=13, driving=defaults))
            restored = DrivingSettings(database.path, defaults, drive, robot_id="robot")
            self.assertEqual(restored._state, SavedDriving(version=13, driving=values))
            with database.connect() as db:
                self.assertEqual(
                    db.execute("SELECT version FROM driving_settings ORDER BY version").fetchall(),
                    [(12,), (13,)],
                )

    async def test_settings_on_wire_update_hold_and_restart(self):
        from minimal_vehicle.driving_settings import DrivingSettings

        defaults = DrivingValues(
            low_linear_mps=0.4,
            high_linear_mps=1,
            low_angular_rps=0.5,
            high_angular_rps=1.5,
            reverse_linear_mps=0.3,
        )
        values = defaults.model_copy(
            update={"high_linear_mps": 0.8, "high_angular_rps": 1.0, "degraded_linear_mps": 0.7}
        )
        outputs = []
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "vehicle.sqlite3"
            drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), outputs.append)
            settings = DrivingSettings(path, defaults, drive, robot_id="robot")
            session = ControlSession("robot", 5, drive, settings=settings)

            async def reply(kind, payload, seq, *, generation=9):
                (response,) = await session.receive(
                    request(kind, payload, seq, generation=generation)
                )
                wire = validate_frame(serialize_envelope(response), "robot")
                self.assertEqual(wire.controller_generation, generation)
                self.assertEqual(wire.request_id, f"envelope-{seq}")
                return wire.payload

            initial = await reply("settings.get", {}, 1)
            self.assertTrue(initial.data.can_apply_driving)
            self.assertEqual(initial.data.snapshot.driving_version, 0)
            self.assertEqual(initial.data.capabilities.driving_defaults, defaults)
            self.assertIsNone((await reply("settings.result", {"request_id": "unknown"}, 2)).data)
            drive.set_input(0.5, -0.5, "high")
            self.assertEqual(outputs[-1], Velocity(0.5, -0.75))

            update = dict(
                group="driving", request_id="edit", expected_version=0, values=values.model_dump()
            )
            result = await reply("settings.apply", update, 3)
            self.assertTrue(result.ok)
            self.assertEqual(result.data.request_id, "edit")
            self.assertEqual(result.data.snapshot.driving_version, 1)
            self.assertEqual(outputs[-1], Velocity(0.4, -0.5))
            self.assertEqual(
                result.data, (await reply("settings.result", {"request_id": "edit"}, 4)).data
            )
            self.assertIsNone(
                (await reply("settings.result", {"request_id": "edit"}, 5, generation=10)).data
            )

            conflict = await reply("settings.apply", dict(update, request_id="stale"), 6)
            self.assertEqual(conflict.error.value, "conflict")
            with patch(
                "minimal_vehicle.driving_settings.DrivingSettings._write",
                side_effect=OSError("write failed"),
            ):
                failure = await reply(
                    "settings.apply",
                    dict(
                        update,
                        request_id="failed",
                        expected_version=1,
                        values=defaults.model_dump(),
                    ),
                    7,
                )
            self.assertEqual(failure.error.value, "unavailable")
            self.assertEqual(outputs[-1], Velocity(0.4, -0.5))
            self.assertEqual(list(Path(directory).iterdir()), [path])
            failed_result = await reply("settings.result", {"request_id": "failed"}, 11)
            self.assertEqual(failed_result.data.reason, "persistence_failed")
            self.assertEqual(failed_result.data.snapshot.driving_version, 1)

            restored_drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), outputs.append)
            restored = DrivingSettings(path, defaults, restored_drive, robot_id="robot")
            session = ControlSession("robot", 5, restored_drive, settings=restored)
            restored_drive.set_input(0.5, -0.5, "high")
            self.assertEqual(outputs[-1], Velocity(0.4, -0.5))
            recovered = (await reply("settings.get", {}, 8)).data.snapshot
            self.assertEqual(recovered.driving, values)
            self.assertEqual(recovered.driving_version, 1)

            logging_restore = dict(
                group="logging",
                request_id="logs",
                expected_version=0,
                restore_defaults=True,
                values={},
            )
            self.assertEqual(
                (await reply("settings.apply", logging_restore, 9)).error.value, "unavailable"
            )
            restore = dict(
                logging_restore, group="driving", request_id="restore", expected_version=1
            )
            self.assertTrue((await reply("settings.apply", restore, 10)).ok)
            self.assertEqual(outputs[-1], Velocity(0.5, -0.75))

    async def test_agent_relays_settings_without_blocking_manual_intents(self):
        from minimal_vehicle.driving_settings import DrivingSettings
        from minimal_vehicle.telemetry import Telemetry

        connected = asyncio.Queue()

        def handshake(connection, request, response):
            response.headers["x-connection-epoch"] = "5"
            return response

        async def peer(socket):
            connected.put_nowait(socket)
            await socket.wait_closed()

        async def receive_type(socket, kind):
            async def matching():
                async for raw in socket:
                    message = json.loads(raw)
                    if message["type"] == kind:
                        return message
                self.fail(f"connection closed before {kind}")

            return await asyncio.wait_for(matching(), 2)

        defaults = DrivingValues(
            low_linear_mps=0.4,
            high_linear_mps=1,
            low_angular_rps=0.5,
            high_angular_rps=1.5,
            reverse_linear_mps=0.3,
        )
        started = asyncio.Event()
        moving = asyncio.Event()
        allow_write = threading.Event()
        loop = asyncio.get_running_loop()

        def publish(velocity):
            if velocity == Velocity(0.5, 0):
                moving.set()

        drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), publish)
        telemetry = Telemetry()
        telemetry.observe_odometry(odometry())
        with tempfile.TemporaryDirectory() as directory:
            settings = DrivingSettings(
                Path(directory) / "vehicle.sqlite3", defaults, drive, robot_id="robot"
            )
            write = settings._write

            def delayed_write(state):
                loop.call_soon_threadsafe(started.set)
                if not allow_write.wait(4):
                    raise OSError("test did not unblock the write")
                write(state)

            async with serve(peer, "127.0.0.1", 0, process_response=handshake) as server:
                port = server.sockets[0].getsockname()[1]
                agent = Agent(
                    f"ws://127.0.0.1:{port}/ws/agent",
                    "robot",
                    "token",
                    drive,
                    settings=settings,
                    telemetry=telemetry,
                )
                agent_task = asyncio.create_task(agent.run())
                try:
                    socket = await asyncio.wait_for(connected.get(), 2)
                    snapshot = (await receive_type(socket, "snapshot"))["payload"]
                    self.assertEqual(snapshot["local_observations"]["odometry"]["frame"], "odom")
                    await socket.send(request("control.acquire", {}))
                    acquired = await receive_type(socket, "response")
                    authority = acquired["payload"]["data"]["authority_id"]

                    with patch.object(settings, "_write", side_effect=delayed_write):
                        await socket.send(
                            request(
                                "settings.apply",
                                {
                                    "group": "driving",
                                    "request_id": "edit",
                                    "expected_version": 0,
                                    "values": {**defaults.model_dump(), "high_linear_mps": 0.8},
                                },
                                2,
                            )
                        )
                        await asyncio.wait_for(started.wait(), 2)
                        await socket.send(
                            request(
                                "drive.intent",
                                {
                                    "authority_id": authority,
                                    "gesture": 1,
                                    "sequence": 1,
                                    "linear": 0.5,
                                    "turn": 0,
                                    "gear": "high",
                                },
                                3,
                            )
                        )
                        await asyncio.wait_for(moving.wait(), 2)
                        self.assertEqual(drive.velocity.linear, 0.5)
                        allow_write.set()
                        response = await receive_type(socket, "response")
                        self.assertTrue(response["payload"]["ok"])
                        self.assertEqual(
                            response["payload"]["data"]["snapshot"]["driving_version"], 1
                        )
                        self.assertEqual(drive.velocity.linear, 0.4)
                finally:
                    allow_write.set()
                    agent_task.cancel()
                    with self.assertRaises(asyncio.CancelledError):
                        await agent_task
