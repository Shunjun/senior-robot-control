"""C2-C8: real native formula/encoder -> shared DTO -> Agent -> snapshot wire."""

import asyncio
import json
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from senior_contracts.snapshot import VehicleTelemetry, VehicleUI
from senior_contracts.wire import serialize_envelope, validate_frame
from websockets.asyncio.server import serve

from minimal_vehicle.agent import Agent
from minimal_vehicle.drive import Drive, DriveConfig
from minimal_vehicle.protocol import ControlSession
from minimal_vehicle.telemetry import Telemetry


class NativeTelemetryTests(unittest.IsolatedAsyncioTestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which("c++") is None:
            raise unittest.SkipTest("C++ compiler is required for native contract evidence")
        cls.temporary = tempfile.TemporaryDirectory(prefix="telemetry-contract-")
        cls.addClassCleanup(cls.temporary.cleanup)
        root = Path(__file__).resolve().parents[2]
        native = root / "minimal_vehicle/native/humble"
        executable = Path(cls.temporary.name) / "native-test"
        subprocess.run(
            [
                "c++",
                "-std=c++17",
                "-O3",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-I" + str(root / "ros2/src/senior_motion_estimation/include"),
                "-I" + str(native),
                str(native / "vehicle_telemetry.cpp"),
                str(native / "vehicle_telemetry_test.cpp"),
                "-o",
                str(executable),
            ],
            check=True,
            capture_output=True,
            text=True,
        )
        result = subprocess.run([str(executable)], check=True, capture_output=True, text=True)
        cls.rows = result.stdout.splitlines()

    def test_native_encoder_bridge_and_wire_keep_null_zero_stamps_and_identity(self):
        telemetry = Telemetry()
        drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None)
        session = ControlSession("robot", 5, drive, telemetry=telemetry)
        for row in self.rows:
            expected = json.loads(row)
            telemetry.observe_vehicle_telemetry(SimpleNamespace(data=row))
            first = session.snapshot()
            for envelope in (first, session.snapshot()):
                wire = json.loads(serialize_envelope(envelope))
                self.assertEqual(wire["payload"]["vehicle_ui"]["vehicle_telemetry"], expected)
                validated = validate_frame(serialize_envelope(envelope), "robot")
                self.assertEqual(
                    validated.payload.vehicle_ui.vehicle_telemetry.model_dump(by_alias=True),
                    expected,
                )
            self.assertIsNone(first.payload.vehicle_ui.wheel_linear_mps)
        samples = [VehicleTelemetry.model_validate_json(row) for row in self.rows]
        self.assertIsNone(samples[0].vx_mps)
        self.assertLess(samples[1].vx_mps, 0)
        self.assertNotEqual(samples[1].imu_stamp_ns, samples[1].interval_end_ns)
        self.assertEqual(samples[2].vx_mps, 0)
        self.assertIsNone(samples[3].vx_mps)
        # No sequence or age admission policy is added by the bridge.
        telemetry.observe_vehicle_telemetry(SimpleNamespace(data=self.rows[0]))
        self.assertEqual(telemetry.vehicle_telemetry.sequence, 1)

    def test_previous_ui_payload_stays_readable_and_omits_the_extension(self):
        drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None)
        session = ControlSession("robot", 5, drive, telemetry=Telemetry())
        ui = json.loads(serialize_envelope(session.snapshot()))["payload"]["vehicle_ui"]
        self.assertNotIn("vehicle_telemetry", ui)
        previous = VehicleUI.model_validate(ui)
        self.assertNotIn("vehicle_telemetry", previous.model_dump(by_alias=True))
        self.assertIsNone(previous.vehicle_telemetry)

    async def test_actual_agent_transports_native_sample_on_heartbeat(self):
        telemetry = Telemetry()
        expected = json.loads(self.rows[1])
        telemetry.observe_vehicle_telemetry(SimpleNamespace(data=self.rows[1]))
        received = asyncio.get_running_loop().create_future()

        async def handler(socket):
            async for raw in socket:
                message = json.loads(raw)
                if message["type"] == "snapshot":
                    # Decode through the same strict registry used by cloud ingress.
                    decoded = validate_frame(raw, "robot")
                    if not received.done():
                        received.set_result(decoded.payload.vehicle_ui.vehicle_telemetry)

        def response(_connection, _request, response):
            response.headers["x-connection-epoch"] = "5"
            return response

        async with serve(handler, "127.0.0.1", 0, process_response=response) as server:
            agent = Agent(
                f"ws://127.0.0.1:{server.sockets[0].getsockname()[1]}",
                "robot",
                "fixture-token",
                Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None),
                telemetry=telemetry,
            )
            task = asyncio.create_task(agent.run())
            try:
                sample = await asyncio.wait_for(received, 3)
                self.assertEqual(sample.model_dump(by_alias=True), expected)
            finally:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
