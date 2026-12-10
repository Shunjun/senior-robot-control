"""Calibration jobs across actual child processes, durable files and agent sockets."""

import asyncio
import json
import subprocess
import sys
import tempfile
import time
import unittest
from dataclasses import asdict, replace
from pathlib import Path
from types import SimpleNamespace
from typing import Literal
from unittest.mock import patch

from pydantic import ValidationError
from senior_contracts.imu_calibration import ImuCalibrationStatus
from senior_contracts.wire import ResponsePayload, validate_frame
from websockets.asyncio.server import serve

from minimal_vehicle.agent import Agent
from minimal_vehicle.drive import Drive, DriveConfig
from minimal_vehicle.imu_calibrate import CaptureConfig
from minimal_vehicle.imu_calibration import Calibration, latest_calibration, save_calibration
from minimal_vehicle.imu_jobs import ImuJobs
from minimal_vehicle.protocol import ControlSession

MEASURE = """
from minimal_vehicle.imu_calibration import StationaryCapture
def measure(config, duration):
    if ready:
        Path(ready).write_text("entered")
        while not Path(release).exists():
            time.sleep(0.01)
    sample = StationaryCapture(robot_id=config.robot_id, source_topic=config.raw_topic,
                               duration=10, started=0)
    for i in range(200):
        sample.observe_odometry(stamp_ns=i+1, linear=0, angular=0.006 if fail else 0,
                                received=i*0.05)
        sample.observe_imu(stamp_ns=1_000_000_000+i*50_000_000, frame_id="gyro",
                           gyro_z=0.0013, received=i*0.05)
    return sample.finish(received=10)
"""


def config_file(root):
    config = root / "vehicle.json"
    config.write_text(
        json.dumps({"robot_id": "robot", "odom_topic": "/odom", "imu_calibration": {}})
    )
    target = Path(str(config) + ".imu-calibration.json")
    record = Calibration(
        robot_id="robot",
        source_topic="/imu/data_raw",
        frame_id="gyro",
        bias_z_rad_s=0.0009,
        sample_count=20,
        duration_seconds=1,
        stamp_span_seconds=0.95,
        receipt_span_seconds=0.95,
        minimum_rad_s=0.0009,
        maximum_rad_s=0.0009,
        stddev_rad_s=0,
    )
    target.write_text(json.dumps(asdict(record)))
    prepared = CaptureConfig.read(config)
    prepared.prepare_database()
    return config, prepared.output_path


def command_builder(*, ready=None, release=None, fail=False, boundary=None):
    code = (
        "import sys,time,os\nfrom pathlib import Path\nimport minimal_vehicle.imu_jobs as jobs\n"
        + f"ready={str(ready) if ready else None!r}\n"
        + f"release={str(release) if release else None!r}\nfail={fail!r}\n"
        + MEASURE
        + "\njobs.capture=measure\n"
    )
    if boundary:
        code += "save=jobs.JobHistory.complete\n"
        code += "def crash(*args):\n"
        if boundary == "after":
            code += "    save(*args)\n"
        code += "    os._exit(17)\njobs.JobHistory.complete=crash\n"
    code += "jobs.worker(Path(sys.argv[1]),sys.argv[2],int(sys.argv[3]))\n"
    return lambda config, job_id, descriptor: [
        sys.executable,
        "-B",
        "-c",
        code,
        str(config),
        job_id,
        str(descriptor),
    ]


async def until(predicate, timeout=5):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() > deadline:
            raise AssertionError("child process did not reach fixture barrier")
        await asyncio.sleep(0.01)


async def terminal(jobs, job_id):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        result = await jobs.status(job_id)
        if result.state not in {"waiting", "sampling"}:
            return result
        await asyncio.sleep(0.01)
    raise AssertionError("job did not settle")


class JobTests(unittest.IsolatedAsyncioTestCase):
    async def test_failed_sql_completion_keeps_prior_measurement_and_failed_job_receipt(self):
        from minimal_vehicle.database import Database

        with tempfile.TemporaryDirectory() as directory:
            config, target = config_file(Path(directory))
            before = latest_calibration(target, robot_id="robot")
            with Database(target).connect() as db:
                db.execute("""CREATE TRIGGER reject_completion BEFORE INSERT ON imu_calibration_jobs
                              WHEN NEW.state='saved'
                              BEGIN SELECT RAISE(ABORT, 'fixture completion failure'); END""")
            jobs = ImuJobs(config)
            try:
                with patch("minimal_vehicle.imu_jobs.worker_command", command_builder()):
                    await jobs.start("storage-failure")
                    outcome = await terminal(jobs, "storage-failure")
                self.assertEqual((outcome.state, outcome.reason), ("failed", "storage_failed"))
                self.assertEqual(latest_calibration(target, robot_id="robot"), before)
                with Database(target).connect() as db:
                    self.assertEqual(
                        db.execute("SELECT count(*) FROM imu_calibrations").fetchone()[0], 1
                    )
                with patch(
                    "minimal_vehicle.imu_jobs.worker_command",
                    side_effect=AssertionError("resampled"),
                ):
                    self.assertEqual(await ImuJobs(config).start("storage-failure"), outcome)
            finally:
                await jobs.close()

    async def test_legacy_profile_and_summary_job_migrate_without_resampling(self):
        from minimal_vehicle.database import Database

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config, target = config_file(root)
            legacy = Path(str(config) + ".imu-calibration.json")
            journal = Path(str(legacy) + ".jobs.json")
            saved = {
                "job_id": "old",
                "state": "saved",
                "summary": {
                    "sample_count": 200,
                    "bias_z_rad_s": 0.0009,
                },
            }
            journal.write_text(
                json.dumps(
                    {
                        "version": 1,
                        "robot_id": "robot",
                        "source_topic": "/imu/data_raw",
                        "latest": "old",
                        "jobs": {"old": {"status": saved}},
                    }
                )
            )
            before = legacy.read_bytes(), journal.read_bytes()
            jobs = ImuJobs(config)
            with patch(
                "minimal_vehicle.imu_jobs.worker_command", side_effect=AssertionError("resampled")
            ):
                self.assertEqual((await jobs.start("old")).state, "saved")
                self.assertEqual((await ImuJobs(config).status()).job_id, "old")
            with Database(target).connect() as db:
                self.assertEqual(
                    db.execute("SELECT count(*) FROM imu_calibrations").fetchone()[0], 1
                )
                self.assertEqual(
                    db.execute(
                        "SELECT calibration_id,summary_sample_count FROM imu_calibration_jobs"
                    ).fetchone(),
                    (None, 200),
                )
            self.assertEqual((legacy.read_bytes(), journal.read_bytes()), before)

    async def test_real_workers_save_or_preserve_existing_profile_and_never_repeat_ids(self):
        for rejected in (False, True):
            with self.subTest(rejected=rejected), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                config, target = config_file(root)
                before = latest_calibration(target, robot_id="robot")
                from minimal_vehicle.imu_runtime import CalibrationApplication

                capture_config = CaptureConfig.read(config)
                capture_config.prepare_database()
                capture_config = replace(capture_config, expected_frame_id="gyro")
                sent = []
                app = CalibrationApplication(capture_config, sent.append)
                app.select()
                jobs = ImuJobs(config, app)
                try:
                    with patch(
                        "minimal_vehicle.imu_jobs.worker_command", command_builder(fail=rejected)
                    ):
                        receipt = await jobs.start("same-job")
                        self.assertEqual(receipt.state, "waiting")
                        result = await terminal(jobs, "same-job")
                    self.assertEqual(result.state, "failed" if rejected else "saved")
                    self.assertFalse(result.applied)
                    # Watcher sends once only after the successful committed worker exit.
                    await asyncio.gather(*tuple(jobs._watchers))
                    self.assertEqual(len(sent), 1 if rejected else 2)
                    self.assertFalse((await jobs.status("same-job")).applied)
                    if not rejected:
                        request = dict(sent[-1])
                        for wrong in ({"calibration_id": "wrong"}, {"request_token": "wrong"}):
                            app.receive(SimpleNamespace(**{**request, **wrong}))
                            self.assertFalse((await jobs.status("same-job")).applied)
                        app.receive(SimpleNamespace(**request))
                        self.assertTrue((await jobs.status("same-job")).applied)
                        result = await jobs.status("same-job")
                    if rejected:
                        self.assertEqual(latest_calibration(target, robot_id="robot"), before)
                        self.assertIsNone(result.summary)
                    else:
                        self.assertEqual(result.summary.sample_count, 200)
                        self.assertAlmostEqual(
                            latest_calibration(target, robot_id="robot").bias_z_rad_s, 0.0013
                        )
                    with patch(
                        "minimal_vehicle.imu_jobs.worker_command",
                        side_effect=AssertionError("resampled"),
                    ):
                        self.assertEqual(await jobs.start("same-job"), result)
                        resumed = ImuJobs(config)
                        self.assertEqual((await resumed.start("same-job")).state, result.state)
                        self.assertFalse((await resumed.status()).applied)
                        self.assertEqual(len(sent), 1 if rejected else 2)
                        self.assertEqual((await resumed.status("absent")).state, "unknown")
                finally:
                    await jobs.close()

    async def test_real_cli_and_web_workers_share_canonical_lock_through_save(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config, target = config_file(root)
            alias = root / "alias.json"
            alias.symlink_to(target)
            alias_config = root / "alias-config.json"
            alias_config.write_text(
                json.dumps(
                    {
                        "robot_id": "robot",
                        "odom_topic": "/odom",
                        "database": "alias.json",
                        "imu_calibration": {},
                    }
                )
            )
            ready, release = root / "ready", root / "release"
            cli_code = (
                "import sys,time\nfrom pathlib import Path\n"
                "import minimal_vehicle.imu_calibrate as cli\n"
                + f"ready={str(ready)!r}\nrelease={str(release)!r}\nfail=False\n"
                + MEASURE
                + "\ncli.capture=measure\ncli.main()\n"
            )
            process = subprocess.Popen(
                [
                    sys.executable,
                    "-B",
                    "-c",
                    cli_code,
                    "--config",
                    str(alias_config),
                    "--duration",
                    "10",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            jobs = ImuJobs(config)
            try:
                await until(ready.exists)
                busy = await jobs.start("blocked-by-cli")
                self.assertEqual((busy.state, busy.reason), ("unknown", "busy"))
                self.assertEqual((await jobs.status()).state, "idle")
                release.touch()
                stdout, stderr = await asyncio.to_thread(process.communicate, timeout=5)
                self.assertEqual(process.returncode, 0, stderr)
                self.assertFalse(json.loads(stdout.splitlines()[-1])["applied"])
                self.assertTrue(alias.is_symlink())
                ready.unlink()
                release.unlink()
                before = latest_calibration(target, robot_id="robot")
                with patch(
                    "minimal_vehicle.imu_jobs.worker_command",
                    command_builder(ready=ready, release=release),
                ):
                    await jobs.start("web-holds-lock")
                    await until(ready.exists)
                    refused = await asyncio.to_thread(
                        subprocess.run,
                        [sys.executable, "-B", "-c", cli_code, "--config", str(alias_config)],
                        capture_output=True,
                        timeout=5,
                    )
                    self.assertNotEqual(refused.returncode, 0)
                    self.assertIn(b"busy", refused.stderr)
                    self.assertEqual(latest_calibration(target, robot_id="robot"), before)
                    self.assertEqual((await jobs.start("different-job")).reason, "busy")
                    release.touch()
                    self.assertEqual((await terminal(jobs, "web-holds-lock")).state, "saved")
                self.assertTrue(Path(str(target) + ".lock").exists())
            finally:
                release.touch()
                if process.poll() is None:
                    process.kill()
                    process.wait()
                await jobs.close()

    async def test_worker_crash_at_save_boundary_is_reconciled_without_resampling(self):
        for boundary in ("before", "after", "same-bytes"):
            with self.subTest(boundary=boundary), tempfile.TemporaryDirectory() as directory:
                config, target = config_file(Path(directory))
                if boundary == "same-bytes":
                    save_calibration(
                        target,
                        Calibration(
                            robot_id="robot",
                            source_topic="/imu/data_raw",
                            frame_id="gyro",
                            bias_z_rad_s=0.0013,
                            sample_count=200,
                            duration_seconds=10,
                            stamp_span_seconds=9.95,
                            receipt_span_seconds=199 * 0.05,
                            minimum_rad_s=0.0013,
                            maximum_rad_s=0.0013,
                            stddev_rad_s=0.0,
                        ),
                    )
                before = latest_calibration(target, robot_id="robot")
                jobs = ImuJobs(config)
                try:
                    with patch(
                        "minimal_vehicle.imu_jobs.worker_command",
                        command_builder(boundary="after" if boundary == "same-bytes" else boundary),
                    ):
                        await jobs.start("interrupted-job")
                        outcome = await terminal(jobs, "interrupted-job")
                    self.assertEqual(
                        outcome.state, "interrupted" if boundary == "before" else "saved"
                    )
                    if boundary != "after":
                        self.assertEqual(latest_calibration(target, robot_id="robot"), before)
                    from minimal_vehicle.database import Database

                    with Database(target).connect() as db:
                        count = db.execute("SELECT count(*) FROM imu_calibrations").fetchone()[0]
                    self.assertEqual(count, {"before": 1, "after": 2, "same-bytes": 3}[boundary])
                    resumed = ImuJobs(config)
                    with patch(
                        "minimal_vehicle.imu_jobs.worker_command",
                        side_effect=AssertionError("resampled"),
                    ):
                        self.assertEqual(await resumed.start("interrupted-job"), outcome)
                finally:
                    await jobs.close()

    async def test_agent_confirms_immediately_keeps_heartbeat_and_recovers_same_job_on_new_socket(
        self,
    ):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config, _ = config_file(root)
            jobs = ImuJobs(config)
            ready, release = root / "ready", root / "release"
            connected = asyncio.Queue()

            def handshake(connection, request, response):
                response.headers["x-connection-epoch"] = "5"
                return response

            async def peer(socket):
                await connected.put(socket)
                await socket.wait_closed()

            async def receive(socket, kind):
                while True:
                    message = json.loads(await asyncio.wait_for(socket.recv(), 2))
                    if message["type"] == "heartbeat.request":
                        await socket.send(json.dumps({**message, "type": "heartbeat.reply"}))
                    if message["type"] == kind:
                        return message

            def request(kind, seq, payload):
                return json.dumps(
                    dict(
                        v=1,
                        type=kind,
                        robot_id="robot",
                        session_id="operator",
                        connection_epoch=5,
                        request_id=f"request-{seq}",
                        seq=seq,
                        expires_at=time.time() + 5,
                        controller_generation=7,
                        payload=payload,
                    )
                )

            drive = Drive(DriveConfig(0.2, 0.5, 0.4, 0.8, 0.2), lambda _: None)
            self.assertNotIn(
                "imu.calibration.v1",
                ControlSession("robot", 5, drive).snapshot().payload.vehicle_ui.capabilities,
            )
            with patch(
                "minimal_vehicle.imu_jobs.worker_command",
                command_builder(ready=ready, release=release),
            ):
                async with serve(peer, "127.0.0.1", 0, process_response=handshake) as server:
                    port = server.sockets[0].getsockname()[1]
                    agent = Agent(
                        f"ws://127.0.0.1:{port}/ws/agent", "robot", "token", drive, imu_jobs=jobs
                    )
                    running = asyncio.create_task(agent.run())
                    try:
                        socket = await asyncio.wait_for(connected.get(), 2)
                        snapshot = await receive(socket, "snapshot")
                        self.assertIn(
                            "imu.calibration.v1", snapshot["payload"]["vehicle_ui"]["capabilities"]
                        )
                        started = time.monotonic()
                        await socket.send(
                            request("imu.calibration.start", 1, {"job_id": "web-job"})
                        )
                        reply = await receive(socket, "response")
                        self.assertEqual(reply["payload"]["data"]["job_id"], "web-job")
                        self.assertLess(time.monotonic() - started, 1)
                        await until(ready.exists)
                        await socket.send(request("imu.calibration.status", 2, {}))
                        self.assertEqual(
                            (await receive(socket, "response"))["payload"]["data"]["state"],
                            "sampling",
                        )
                        await receive(socket, "heartbeat.request")
                        await socket.close()
                        replacement = await asyncio.wait_for(connected.get(), 3)
                        await receive(replacement, "snapshot")
                        await replacement.send(
                            request("imu.calibration.status", 3, {"job_id": "web-job"})
                        )
                        self.assertEqual(
                            (await receive(replacement, "response"))["payload"]["data"]["state"],
                            "sampling",
                        )
                        release.touch()
                        self.assertEqual((await terminal(jobs, "web-job")).state, "saved")
                    finally:
                        release.touch()
                        running.cancel()
                        await asyncio.gather(running, return_exceptions=True)
                        await jobs.close()


class ContractTests(unittest.TestCase):
    def test_reader_first_contract_accepts_confirmed_saved_but_old_reader_rejects_it(self):
        class OldStatus(ImuCalibrationStatus):
            # //Compatible: model the deployed false-only reader for the rollout boundary.
            applied: Literal[False] = False

        value = dict(
            job_id="job", state="saved", summary=dict(sample_count=100, bias_z_rad_s=0.0013)
        )
        self.assertFalse(OldStatus(**value).applied)
        status = ImuCalibrationStatus(**value, applied=True)
        wire = ResponsePayload(
            request_type="imu.calibration.status", ok=True, data=status.model_dump(mode="json")
        )
        self.assertTrue(wire.data["applied"])
        with self.assertRaises(ValidationError):
            OldStatus.model_validate(status.model_dump(mode="json"))

    def test_strict_shared_contracts_reject_browser_parameters_and_private_result_fields(self):
        base = dict(
            v=1,
            type="imu.calibration.start",
            robot_id="robot",
            session_id="operator",
            connection_epoch=1,
            request_id="wire-id",
            seq=1,
            expires_at=time.time() + 5,
        )
        self.assertEqual(
            validate_frame(
                json.dumps({**base, "payload": {"job_id": "stable-id"}}).encode(), "robot"
            ).payload.job_id,
            "stable-id",
        )
        with self.assertRaises(ValueError):
            validate_frame(
                json.dumps(
                    {**base, "payload": {"job_id": "stable-id", "duration_seconds": 10}}
                ).encode(),
                "robot",
            )
        for data in (
            {"state": "saved"},
            {"state": "idle", "profile_path": "/secret"},
            {"state": "idle", "applied": True},
        ):
            with self.subTest(data=data), self.assertRaises(ValidationError):
                ImuCalibrationStatus.model_validate(data)
        with self.assertRaises(ValidationError):
            ResponsePayload(request_type="imu.calibration.start", ok=True)


if __name__ == "__main__":
    unittest.main()
