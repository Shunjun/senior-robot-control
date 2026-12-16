import asyncio
import json
import unittest
from http import HTTPStatus
from types import SimpleNamespace
from unittest.mock import patch

from senior_contracts.wire import validate_frame
from websockets.asyncio.server import serve

from minimal_vehicle.agent import Agent, AuthenticationError
from minimal_vehicle.drive import ChassisLink, Drive, DriveConfig, Velocity
from minimal_vehicle.protocol import ControlSession


def frame(kind, seq, payload=None, *, epoch=5, session="browser", generation=1):
    value = dict(
        v=1,
        type=kind,
        robot_id="robot",
        session_id=session,
        connection_epoch=epoch,
        request_id=f"{session}-{seq}",
        seq=seq,
        expires_at=1,
        payload=payload or {},
    )
    if kind in {"control.acquire", "control.release", "drive.stop", "drive.intent"}:
        value["controller_generation"] = generation
    return json.dumps(value)


def intent(seq, authority, gesture=1, linear=1, sample_seq=None, **identity):
    return frame(
        "drive.intent",
        seq,
        dict(
            authority_id=authority,
            gesture=gesture,
            sequence=seq if sample_seq is None else sample_seq,
            linear=linear,
            turn=0,
            gear="high",
        ),
        **identity,
    )


class SessionTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.outputs = []
        self.drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), self.outputs.append)
        self.session = ControlSession("robot", 5, self.drive)

    def reply(self, raw):
        outbound = self.session.receive(raw)
        self.assertEqual(outbound[0].type, "response")
        return outbound[0].payload

    def acquire(self, seq=1, **identity):
        response = self.reply(frame("control.acquire", seq, **identity))
        self.assertTrue(response.ok)
        return response.data.authority_id

    def test_snapshot_uses_web_actions_and_capabilities(self):
        report = self.session.snapshot().payload.vehicle_ui
        self.assertEqual(report.allowed_actions, ["acquire"])
        self.assertEqual(report.capabilities, ["runtime.v1", "motion.intent.v1"])
        self.drive.estop()
        report = self.session.snapshot().payload.vehicle_ui
        self.assertEqual(report.allowed_actions, ["estop_reset"])
        self.assertEqual(report.capabilities, ["runtime.v1", "motion.intent.v1"])

    def test_zero_stop_release_and_epoch_cut_off_old_input(self):
        authority = self.acquire()
        self.assertEqual(self.session.receive(intent(2, authority)), [])
        self.assertEqual(self.outputs[-1], Velocity(1, 0))
        self.session.receive(intent(3, authority, linear=0))
        self.session.receive(intent(4, authority))
        self.assertEqual(self.outputs[-1], Velocity(0, 0))

        self.session.receive(intent(5, authority, gesture=2))
        self.assertTrue(
            self.reply(
                frame(
                    "drive.stop",
                    6,
                    {"authority_id": authority, "gesture": 2},
                )
            ).ok
        )
        self.session.receive(intent(7, authority, gesture=2))
        self.assertEqual(self.outputs[-1], Velocity(0, 0))

        self.session.receive(intent(8, authority, gesture=3))
        self.assertEqual(self.outputs[-1], Velocity(1, 0))
        self.assertTrue(self.reply(frame("control.release", 9, {"authority_id": authority})).ok)
        self.session.receive(intent(10, authority, gesture=4))
        self.assertEqual(self.outputs[-1], Velocity(0, 0))

        current = self.acquire(11, generation=2, session="new-browser")
        self.session.receive(intent(12, current, generation=2, session="new-browser"))
        self.assertFalse(self.reply(frame("control.acquire", 13)).ok)
        self.session.receive(
            intent(13, current, generation=2, session="new-browser", linear=0, sample_seq=12)
        )
        self.assertEqual(self.outputs[-1], Velocity(1, 0))

        self.session.close()
        replacement = ControlSession("robot", 6, self.drive)
        replacement.receive(intent(14, current, generation=2, session="new-browser", epoch=6))
        self.assertEqual(self.outputs[-1], Velocity(0, 0))
        self.assertEqual(replacement.receive(frame("control.acquire", 15)), [])

    def test_relay_release_uses_trusted_generation(self):
        authority = self.acquire(generation=2)
        self.session.receive(intent(2, authority, generation=2))
        self.assertFalse(self.reply(frame("control.release", 0, generation=1, session="relay")).ok)
        self.assertEqual(self.outputs[-1], Velocity(1, 0))
        self.assertTrue(self.reply(frame("control.release", 0, generation=2, session="relay")).ok)
        self.session.receive(intent(3, authority, generation=2))
        self.drive.observe(None, None)
        self.assertEqual(self.outputs[-1], Velocity(0, 0))

    def test_chassis_disconnect_preserves_manual_authority_and_gesture(self):
        self.drive.update_chassis_link(ChassisLink("first", True))
        authority = self.acquire()
        self.session.receive(intent(2, authority))
        self.assertEqual(self.outputs[-1], Velocity(1, 0))

        self.drive.update_chassis_link(ChassisLink("first", False))
        self.session.receive(intent(3, authority))
        self.assertEqual(self.drive.velocity, Velocity())
        self.drive.update_chassis_link(ChassisLink("second", True))
        self.session.receive(intent(4, authority, sample_seq=3))  # Old gesture sample.
        self.assertEqual(self.drive.velocity, Velocity())
        self.assertEqual(self.session.authority.identifier, authority)
        self.session.receive(intent(5, authority))
        self.assertEqual(self.drive.velocity, Velocity(1, 0))

        self.drive.estop()
        self.drive.update_chassis_link(ChassisLink("third", True))
        self.session.receive(intent(6, authority))
        self.assertTrue(self.drive.estop_latched)
        self.assertEqual(self.drive.velocity, Velocity())

    async def test_estop_revision_and_intent_timeout(self):
        authority = self.acquire()
        self.session.receive(intent(2, authority))
        await asyncio.sleep(0.34)
        self.drive.observe(None, None)
        self.assertEqual(self.outputs[-1], Velocity(0, 0))
        self.session.receive(intent(3, authority))
        self.assertEqual(self.outputs[-1], Velocity(1, 0))
        estop = frame("safety.estop", 4)
        response, report = self.session.receive(estop)
        self.assertTrue(response.payload.ok)
        ui = report.payload.vehicle_ui
        self.assertEqual(ui.confirmed_estop_status, "software_latched")
        self.assertEqual(self.outputs[-1], Velocity(0, 0))
        self.session.receive(intent(5, authority, gesture=2))
        self.assertEqual(self.outputs[-1], Velocity(0, 0))
        self.assertFalse(self.reply(frame("safety.estop.reset", 6, {"revision": 0})).ok)
        reset = frame("safety.estop.reset", 7, {"revision": ui.estop_revision})
        self.assertTrue(self.reply(reset).ok)
        self.assertTrue(self.reply(reset).ok)
        self.assertTrue(self.reply(estop).ok)
        self.assertFalse(self.drive.estop_latched)
        self.session.receive(intent(8, authority, gesture=3))
        self.assertEqual(self.outputs[-1], Velocity(0, 0))
        self.assertTrue(self.reply(frame("control.acquire", 9)).ok)
        unsupported = self.reply(frame("settings.get", 10))
        self.assertEqual(unsupported.error.value, "unavailable")


class AgentTests(unittest.IsolatedAsyncioTestCase):
    async def test_video_is_scoped_to_the_current_offer_and_agent_epoch(self):
        connected = asyncio.Queue()
        opened = asyncio.Queue()
        closed = asyncio.Queue()
        candidates = asyncio.Queue()
        release_first = asyncio.Event()
        epochs = iter((5, 6))
        outputs = []
        drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), outputs.append)

        class Preview:
            async def offer(self, robot_id, offer):
                assert robot_id == "robot"
                self.sdp = offer.sdp
                opened.put_nowait(self.sdp)
                return SimpleNamespace(sdp="answer")

            async def add_ice_candidate(self, candidate):
                candidates.put_nowait(candidate)

            async def close(self):
                closed.put_nowait(self.sdp)
                if self.sdp in {"first", "second"}:
                    await release_first.wait()

        def handshake(_connection, request, response):
            self.assertEqual(request.headers["Authorization"], "Bearer test-token")
            response.headers["x-connection-epoch"] = str(next(epochs))
            return response

        async def peer(socket):
            connected.put_nowait(socket)
            await socket.wait_closed()

        async def receive(socket, kind):
            while (message := json.loads(await asyncio.wait_for(socket.recv(), 2)))["type"] != kind:
                pass
            return message

        async def queue_get(queue):
            return await asyncio.wait_for(queue.get(), 2)

        async def connect():
            socket = await queue_get(connected)
            heartbeat = await receive(socket, "heartbeat.request")
            await socket.send(
                json.dumps({**heartbeat, "type": "heartbeat.reply", "server_time": 100})
            )
            return socket

        async def offer(socket, seq, sdp, *, epoch=5):
            await socket.send(frame("video.offer", seq, {"sdp": sdp}, epoch=epoch))

        with patch("minimal_vehicle.agent.INITIAL_RETRY_SECONDS", 0.02):
            async with serve(peer, "127.0.0.1", 0, process_response=handshake) as server:
                port = server.sockets[0].getsockname()[1]
                agent = Agent(
                    f"ws://127.0.0.1:{port}/ws/agent",
                    "robot",
                    "test-token",
                    drive,
                    make_video=Preview,
                )
                task = asyncio.create_task(agent.run())
                try:
                    first = await connect()
                    await offer(first, 1, "first")
                    self.assertEqual(await queue_get(opened), "first")
                    answer = await receive(first, "video.answer")
                    self.assertEqual(
                        (answer["session_id"], answer["request_id"], answer["connection_epoch"]),
                        ("browser", "browser-1", 5),
                    )
                    await first.send(frame("video.close", 3))
                    self.assertEqual(await queue_get(closed), "first")
                    await offer(first, 4, "second")
                    # Management and control remain responsive while the first peer closes.
                    await first.send(frame("control.acquire", 5))
                    reply = await receive(first, "response")
                    self.assertTrue(reply["payload"]["ok"])
                    self.assertEqual(await queue_get(opened), "second")
                    self.assertEqual(
                        (await receive(first, "video.answer"))["request_id"], "browser-4"
                    )
                    await first.send(frame("video.close", 3))
                    await first.send(frame("video.candidate", 2, {"candidate": "candidate:old"}))
                    await first.send(
                        frame("video.candidate", 6, {"candidate": "candidate:current"})
                    )
                    self.assertEqual(await queue_get(candidates), "candidate:current")
                    self.assertTrue(closed.empty())
                    await first.close()
                    self.assertEqual(await queue_get(closed), "second")
                    self.assertEqual(outputs[-1], Velocity(0, 0))

                    second = await connect()
                    await offer(second, 7, "stale", epoch=5)
                    await offer(second, 8, "current", epoch=6)
                    self.assertEqual(await queue_get(opened), "current")
                    answer = await receive(second, "video.answer")
                    self.assertEqual(
                        (answer["connection_epoch"], answer["request_id"]), (6, "browser-8")
                    )
                    await second.send(frame("video.close", 9, epoch=6))
                    self.assertEqual(await queue_get(closed), "current")
                    release_first.set()
                finally:
                    release_first.set()
                    task.cancel()
                    await asyncio.gather(task, return_exceptions=True)

    async def test_socket_heartbeat_reply_matching_timeout_and_reconnect(self):
        connected = asyncio.Queue()
        outputs = []
        drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), outputs.append)
        epochs = iter((5, 6, 7))

        def handshake(connection, request, response):
            self.assertEqual(request.path, "/ws/agent")
            self.assertEqual(request.headers["Authorization"], "Bearer test-token")
            response.headers["x-connection-epoch"] = str(next(epochs))
            return response

        async def peer(socket):
            connected.put_nowait(socket)
            await socket.wait_closed()

        async def receive(socket):
            raw = await asyncio.wait_for(socket.recv(), 3)
            return json.loads(raw)

        async def receive_control_or_heartbeat(socket):
            while (message := await receive(socket))["type"] == "snapshot":
                continue
            return message

        async def next_connection(epoch):
            socket = await asyncio.wait_for(connected.get(), 4)
            heartbeat = await receive(socket)
            self.assertEqual(
                set(heartbeat),
                {
                    "v",
                    "type",
                    "robot_id",
                    "connection_epoch",
                    "nonce",
                    "sent_at",
                },
            )
            self.assertEqual(heartbeat["type"], "heartbeat.request")
            self.assertEqual(heartbeat["connection_epoch"], epoch)
            snapshot = await receive(socket)
            validate_frame(json.dumps(snapshot).encode(), "robot")
            self.assertEqual(snapshot["type"], "snapshot")
            self.assertIsNone(snapshot["payload"]["map_ref"])
            self.assertFalse(snapshot["payload"]["localized"])
            self.assertEqual(snapshot["connection_epoch"], epoch)
            return socket, heartbeat

        def heartbeat_reply(request, **overrides):
            return json.dumps(
                {**request, "type": "heartbeat.reply", "server_time": 100, **overrides}
            )

        with patch("minimal_vehicle.agent.INITIAL_RETRY_SECONDS", 0.02):
            async with serve(peer, "127.0.0.1", 0, process_response=handshake) as server:
                port = server.sockets[0].getsockname()[1]
                agent = Agent(f"ws://127.0.0.1:{port}/ws/agent", "robot", "test-token", drive)
                task = asyncio.create_task(agent.run())
                try:
                    first, heartbeat = await next_connection(5)
                    await first.send(heartbeat_reply(heartbeat))
                    await first.send(frame("control.acquire", 1))
                    reply = await receive(first)
                    validate_frame(json.dumps(reply).encode(), "robot")
                    self.assertEqual(reply["controller_generation"], 1)
                    self.assertEqual(reply["seq"], 1)
                    self.assertEqual(reply["request_id"], "browser-1")
                    self.assertEqual(reply["session_id"], "browser")
                    self.assertEqual(reply["expires_at"], 1)
                    authority = reply["payload"]["data"]["authority_id"]
                    await first.send(intent(2, authority))
                    next_msg = await receive(first)
                    self.assertEqual(next_msg["type"], "heartbeat.request")
                    self.assertNotEqual(next_msg["nonce"], heartbeat["nonce"])
                    self.assertAlmostEqual(
                        next_msg["sent_at"] - heartbeat["sent_at"], 1, delta=0.25
                    )
                    self.assertEqual(outputs[-1], Velocity(1, 0))
                    last_pairing = asyncio.get_running_loop().time()
                    await first.send(heartbeat_reply(next_msg))
                    third = await receive_control_or_heartbeat(first)
                    self.assertEqual(third["type"], "heartbeat.request")
                    await first.send(heartbeat_reply(third, sent_at=third["sent_at"] - 1))
                    await first.send(heartbeat_reply(third, robot_id="other"))
                    await first.send(heartbeat_reply(third, connection_epoch=6))
                    await first.send(heartbeat_reply(third, nonce="wrong"))
                    await first.send(heartbeat_reply(next_msg))
                    await asyncio.wait_for(first.wait_closed(), 5)
                    elapsed = asyncio.get_running_loop().time() - last_pairing
                    self.assertAlmostEqual(elapsed, 5, delta=0.4)

                    second, heartbeat = await next_connection(6)
                    self.assertEqual(outputs[-1], Velocity(0, 0))
                    await second.send(heartbeat_reply(heartbeat))
                    await second.send(intent(3, authority, epoch=6))
                    await second.send(frame("control.acquire", 4, epoch=6))
                    reply = await receive_control_or_heartbeat(second)
                    self.assertEqual(outputs[-1], Velocity(0, 0))
                    authority = reply["payload"]["data"]["authority_id"]
                    await second.send(intent(5, authority, epoch=6))
                    self.assertEqual(
                        (await receive_control_or_heartbeat(second))["type"], "heartbeat.request"
                    )
                    self.assertEqual(outputs[-1], Velocity(1, 0))
                    await second.close()
                    await next_connection(7)
                    self.assertEqual(outputs[-1], Velocity(0, 0))
                finally:
                    task.cancel()
                    with self.assertRaises(asyncio.CancelledError):
                        await task

    async def test_authentication_failure_does_not_retry(self):
        attempts = 0

        def deny(connection, request):
            nonlocal attempts
            attempts += 1
            return connection.respond(HTTPStatus.FORBIDDEN, "test device token rejected")

        async def peer(socket):
            self.fail("authentication failure must prevent upgrade")

        drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None)
        async with serve(peer, "127.0.0.1", 0, process_request=deny) as server:
            port = server.sockets[0].getsockname()[1]
            agent = Agent(f"ws://127.0.0.1:{port}/ws/agent", "robot", "test-token", drive)
            with self.assertRaises(AuthenticationError):
                await asyncio.wait_for(agent.run(), 2)
            self.assertEqual(attempts, 1)
