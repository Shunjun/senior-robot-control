import asyncio
import inspect
import json
import math
import os
import sqlite3
import tempfile
import unittest
from array import array
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from struct import calcsize, pack, pack_into, unpack_from
from threading import Event
from time import monotonic
from types import SimpleNamespace as NS
from unittest.mock import patch

from senior_contracts.snapshot import RobotPosePayload, ScanPointPayload, VehicleDimensions
from senior_contracts.wire import serialize_envelope, validate_frame
from test_agent import frame, intent
from websockets.asyncio.server import serve

from minimal_vehicle.agent import Agent, run_vehicle
from minimal_vehicle.drive import Drive, DriveConfig, Velocity
from minimal_vehicle.map_storage import MapStorage, Receipt, graph_files
from minimal_vehicle.mapping import Mapping
from minimal_vehicle.protocol import ControlSession
from minimal_vehicle.raster import CellDisplay, Geometry, cell_raster
from minimal_vehicle.slam_io import (
    MappedObservation,
    MappedScan,
    ReceivedScan,
    SlamError,
    SlamIO,
    SlamSession,
    occupancy_raster,
)
from minimal_vehicle.stable_checkpoint import FixedCapture, FixedCheckpoint, FixedCutProof
from minimal_vehicle.telemetry import Telemetry


def operation(kind, seq, operation_id, generation=None, **body):
    if generation is not None:
        body["expected_generation"] = generation
    return frame(kind, seq, {"operation_id": operation_id, "body": body})


async def until(predicate, timeout=5):
    async def poll():
        while not (value := predicate()):
            await asyncio.sleep(0.01)
        return value

    return await asyncio.wait_for(poll(), timeout)


def sample(value):
    return NS(
        info=NS(
            width=33,
            height=2,
            resolution=0.05,
            origin=NS(
                position=NS(x=0.0, y=0.0),
                orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        ),
        data=array("b", [-1] * 65 + [value]),
    )


class FixtureSession:
    def __init__(self, wake):
        self.wake = wake
        self.latest = None
        self.stable_grid = None
        self.display_changed = None
        self.observation = None
        self.alive = True
        self.fail_save = False
        self.pending_serialization = None
        self.fixed_hint = None
        self.restored_fixed = None
        self.cell_owner = False

    def emit(self, message):
        self.latest = message
        self.wake()

    async def checkpoint(self, prefix):
        if self.fail_save:
            raise SlamError("fixture serialization failure")
        graph, scan_data = graph_files(prefix)
        graph.write_text(str(self.latest.data[-1]))
        scan_data.write_bytes(b"fixture scan data")
        return self.latest

    async def close(self):
        self.alive = False


class FixtureSlam:
    def __init__(self):
        self.active = None
        self.native = False
        self.fail_restore = False
        self.restored_had_fixed = None
        self.starting = asyncio.Event()
        self.gate = asyncio.Event()
        self.gate.set()

    async def start(self, graph, wake):
        self.starting.set()
        await self.gate.wait()
        session = FixtureSession(wake)
        if graph is not None:
            self.restored_had_fixed = graph.with_suffix(".fixed").exists()
            if self.fail_restore:
                raise SlamError("fixture deserialization failure")
            session.emit(sample(int(graph_files(graph)[0].read_text())))
        return session

    async def close(self):
        if self.active is not None:
            await self.active.close()


class CheckpointStorageTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.storage = MapStorage(self.root)
        self.storage.open()
        self.storage.change("a", Receipt("create", "create", 1), create=("a", "Stock"))
        self.prefix = self.root / "graph"
        self.graph, self.scan = graph_files(self.prefix)
        self.graph.write_bytes(b"old graph")
        self.scan.write_bytes(b"old scan data")
        self.raster = occupancy_raster(sample(11))

    def fixed(self, sequence):
        def string(value):
            return pack("<I", len(value)) + value

        digest = b"a" * 64
        name = b"reference"
        # Empty native record with a one-cell extent. The C++ replay separately
        # checks real serialized members and performs native reconstruction.
        metadata = string(name) + string(digest) + pack("<d", 0.05)
        body = pack("<ddqqqqQQQQI", 0.0, 0.0, 0, 0, 1, 1, 0, 0, 0, 0xAF64724C8602EB6E, 1)
        body += string(b"a") + pack("<dddII", 0.0, 0.0, 0.0, 0, 0)
        payload = pack("<8sIQQ", b"MVFIXED\0", 1, 28 + len(metadata) + len(body), sequence)
        payload += metadata + body
        proof = FixedCutProof(
            sequence,
            name.decode(),
            digest.decode(),
            sha256(self.graph.read_bytes()).digest(),
            sha256(self.scan.read_bytes()).digest(),
            sha256(payload).digest(),
        )
        return FixedCheckpoint(payload, proof)

    def test_native_receipt_rejects_raster_from_another_cut(self):
        fixed = self.fixed(1)
        fixed.stage_restore(self.prefix)
        pixels = self.prefix.with_suffix(".fixed-grid")
        pixels.write_bytes(b"\x00")
        proof = self.prefix.with_suffix(".fixed-proof")
        proof.write_bytes(proof.read_bytes() + sha256(pixels.read_bytes()).digest())
        self.assertEqual(FixedCapture.read(self.prefix).raster.tiles, (b"\x00",))
        pixels.write_bytes(b"\xff")
        with self.assertRaises(ValueError):
            FixedCapture.read(self.prefix)

    def test_v1_and_v2_receipts_keep_graph_and_payload_binding(self):
        old = self.fixed(1)
        for version in (1, 2):
            with self.subTest(version=version):
                payload = bytearray(old.payload)
                payload[8:12] = pack("<I", version)
                if version == 2:
                    payload += pack("<I", 0)  # Empty inferred-source table.
                    payload[12:20] = pack("<Q", len(payload))
                fixed = FixedCheckpoint(
                    bytes(payload), replace(old.proof, payload_sha256=sha256(payload).digest())
                )
                fixed.stage_restore(self.prefix)
                pixels = self.prefix.with_suffix(".fixed-grid")
                pixels.write_bytes(b"\x00")
                proof = self.prefix.with_suffix(".fixed-proof")
                proof.write_bytes(proof.read_bytes() + sha256(pixels.read_bytes()).digest())
                self.assertEqual(FixedCapture.read(self.prefix).fixed.payload, fixed.payload)
                self.graph.write_bytes(b"wrong graph")
                with self.assertRaises(ValueError):
                    FixedCapture.read(self.prefix)
                self.graph.write_bytes(b"old graph")
                self.prefix.with_suffix(".fixed").write_bytes(fixed.payload[:-1] + b"!")
                with self.assertRaises(ValueError):
                    FixedCapture.read(self.prefix)

    def test_repeated_saves_keep_one_group_and_database_small(self):
        size = (self.root / "vehicle.db").stat().st_size
        key = None
        for fixed in (False, True):
            for sequence in range(4):
                self.graph.write_bytes(b"g" * (sequence + 1) * 1_000_000)
                self.scan.write_bytes(b"s" * (sequence + 1) * 1_000_000)
                if fixed:
                    catalog = self.storage.save_fixed(
                        "a",
                        self.raster,
                        self.prefix,
                        self.fixed(sequence),
                        expected_checkpoint_id=key,
                        expected_generation=1,
                    )
                else:
                    catalog = self.storage.save(
                        "a", self.raster, self.prefix, expected_generation=1
                    )
                key = catalog.entries["a"].checkpoint_id
                self.assertEqual(
                    self.storage.read_checkpoint("a").posegraph, self.graph.read_bytes()
                )
                self.assertEqual(len(list((self.root / "map-files").iterdir())), 1)
        self.assertLessEqual((self.root / "vehicle.db").stat().st_size, size + 8192)

    def test_incomplete_files_do_not_replace_current(self):
        self.storage.save("a", self.raster, self.prefix, expected_generation=1)
        prior = self.storage.read_checkpoint("a")
        self.scan.unlink()
        with self.assertRaises(OSError):
            self.storage.save("a", self.raster, self.prefix, expected_generation=1)
        self.assertEqual(self.storage.read_checkpoint("a"), prior)

    def test_interrupted_install_and_failed_pointer_commit_recover_only_owned_groups(self):
        self.storage.save("a", self.raster, self.prefix, expected_generation=1)
        prior = self.storage.read_checkpoint("a")
        unknown = self.root / "map-files" / ("f" * 32)
        unknown.mkdir()
        (unknown / "user-file").write_bytes(b"keep")
        with patch("minimal_vehicle.checkpoint_files.sync_directory", side_effect=OSError("disk")):
            with self.assertRaises(OSError):
                self.storage.save("a", self.raster, self.prefix, expected_generation=1)
        self.assertEqual(self.storage.read_checkpoint("a"), prior)
        with self.storage.database.connect(write=True) as db:
            db.execute("""CREATE TRIGGER reject_pointer BEFORE UPDATE OF checkpoint_key ON maps
                        BEGIN SELECT RAISE(ABORT, 'pointer failure'); END""")
        with self.assertRaises(sqlite3.IntegrityError):
            self.storage.save("a", self.raster, self.prefix, expected_generation=1)
        self.assertEqual(self.storage.read_checkpoint("a"), prior)
        reopened = MapStorage(self.root)
        reopened.open()
        self.assertEqual(reopened.read_checkpoint("a"), prior)
        self.assertEqual(
            set(p.name for p in (self.root / "map-files").iterdir()),
            {prior.checkpoint_id, unknown.name},
        )

    def test_corrupt_or_missing_published_member_is_rejected(self):
        self.storage.save_fixed(
            "a",
            self.raster,
            self.prefix,
            self.fixed(1),
            expected_checkpoint_id=None,
            expected_generation=1,
        )
        prior = self.storage.read_checkpoint("a")
        group = self.root / "map-files" / prior.checkpoint_id
        for name in ("map.posegraph", "map.data", "map.fixed"):
            path = group / name
            original = path.read_bytes()
            path.write_bytes(b"broken")
            with self.assertRaises(ValueError):
                self.storage.read_checkpoint("a")
            path.unlink()
            with self.assertRaises(OSError):
                self.storage.read_checkpoint("a")
            path.write_bytes(original)
        self.assertEqual(self.storage.read_checkpoint("a"), prior)

    def test_fixed_checkpoint_failure_and_stale_cuts_preserve_paired_row(self):
        current = self.storage.save_fixed(
            "a",
            self.raster,
            self.prefix,
            self.fixed(1),
            expected_checkpoint_id=None,
            expected_generation=1,
        )
        prior = self.storage.read_checkpoint("a")
        stable_id = prior.checkpoint_id
        self.graph.write_bytes(b"next graph")
        next_fixed = self.fixed(2)
        changed_raster = occupancy_raster(sample(22))
        with self.assertRaises(ValueError):
            self.storage.save_fixed(
                "a",
                changed_raster,
                self.prefix,
                prior.fixed,
                expected_checkpoint_id=stable_id,
                expected_generation=1,
            )
        corrupt = replace(next_fixed, payload=next_fixed.payload[:-1] + b"\x01")
        with self.assertRaises(ValueError):
            self.storage.save_fixed(
                "a",
                changed_raster,
                self.prefix,
                corrupt,
                expected_checkpoint_id=stable_id,
                expected_generation=1,
            )
        for stale_id, stale_generation in ((None, 1), (stable_id, 0)):
            with self.assertRaises(ValueError):
                self.storage.save_fixed(
                    "a",
                    changed_raster,
                    self.prefix,
                    next_fixed,
                    expected_checkpoint_id=stale_id,
                    expected_generation=stale_generation,
                )
        with sqlite3.connect(self.root / "vehicle.db") as db:
            db.execute("""CREATE TRIGGER fail_extension BEFORE UPDATE OF checkpoint_key ON maps
                        WHEN NEW.payload_sha256 IS NOT NULL
                        BEGIN SELECT RAISE(ABORT, 'fixture extension failure'); END""")
        with self.assertRaises(sqlite3.IntegrityError):
            self.storage.save_fixed(
                "a",
                changed_raster,
                self.prefix,
                next_fixed,
                expected_checkpoint_id=stable_id,
                expected_generation=1,
            )
        with self.assertRaises(ValueError):
            self.storage.save("a", changed_raster, self.prefix, expected_generation=1)
        self.assertEqual(self.storage.read_checkpoint("a"), prior)
        self.assertEqual(self.storage.open(), current)

    def test_clear_rejects_old_stock_and_fixed_writes_and_soft_delete_keeps_history(self):
        self.storage.save("a", self.raster, self.prefix, expected_generation=1)
        prior = self.storage.read_checkpoint("a")
        cleared = self.storage.clear("a", Receipt("clear", "clear", 2), expected_generation=1)
        self.assertIsNone(cleared.entries["a"].checkpoint_id)
        with self.assertRaises(OSError):
            self.storage.read_checkpoint("a")
        with self.assertRaises(ValueError):
            self.storage.save("a", self.raster, self.prefix, expected_generation=1)
        with self.assertRaises(ValueError):
            self.storage.save_fixed(
                "a",
                self.raster,
                self.prefix,
                self.fixed(1),
                expected_checkpoint_id=prior.checkpoint_id,
                expected_generation=1,
            )
        self.storage.save("a", self.raster, self.prefix, expected_generation=2)
        deleted = self.storage.change(None, Receipt("delete", "delete", 3), delete="a")
        self.assertEqual(deleted.entries, {})
        self.assertIsNone(deleted.active_id)
        with self.storage.database.connect() as db:
            key, deleted_at = db.execute("SELECT checkpoint_key,deleted_at_us FROM maps").fetchone()
            self.assertIsNotNone(deleted_at)
            self.assertEqual(len(list((self.root / "map-files").iterdir())), 1)
            self.assertEqual(
                (self.root / "map-files" / key / "map.posegraph").read_bytes(), prior.posegraph
            )
        self.assertEqual(self.storage.receipt("clear").generation, 2)
        self.assertEqual(self.storage.receipt("clear").map_id, "a")
        self.assertEqual(self.storage.receipt("create").map_id, "a")
        self.assertEqual(self.storage.receipt("delete").map_id, "a")
        self.assertEqual(self.storage.open(), deleted)


class MappingTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.scratch = tempfile.TemporaryDirectory()
        self.addCleanup(self.scratch.cleanup)
        self.root = Path(self.scratch.name)
        self.drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None)
        await self.open_mapping()
        self.addAsyncCleanup(self.close_mapping)

    async def open_mapping(self):
        self.slam = FixtureSlam()
        self.mapping = await Mapping.open(self.root, self.slam)
        self.worker = asyncio.create_task(self.mapping.run())
        self.session = ControlSession("robot", 5, self.drive, mapping=self.mapping)

    async def close_mapping(self):
        self.session.close()
        await self.mapping.close()
        await self.worker

    async def reply(self, raw):
        replies = self.session.receive(raw)
        if inspect.isawaitable(replies):
            replies = await replies
        (result,) = replies
        return validate_frame(serialize_envelope(result), "robot").payload

    async def catalog(self):
        return (await self.reply(frame("map.catalog", 1))).data

    async def test_native_content_hint_keeps_running_watermark_separate(self):
        session = SlamSession.__new__(SlamSession)
        session._closed = False
        session._process = NS(returncode=None)
        session._io = NS(loop=asyncio.get_running_loop())
        session.fixed_hint = None
        session.cell_owner = False
        session.latest = None
        wakes = []
        session._changed = lambda: wakes.append(True)
        event = {
            "kind": "scan",
            "fixed": True,
            "reference_generation": "owner",
            "graph_sequence": 1,
            "evidence_revision": 3,
            "persistent_revision": 3,
        }
        session._receive_fixed(NS(data=json.dumps(event)))
        await asyncio.sleep(0)
        self.assertEqual(session.fixed_hint, ("owner", 1, 3))
        for revision in range(4, 101):
            event["evidence_revision"] = revision
            session._receive_fixed(NS(data=json.dumps(event)))
        await asyncio.sleep(0)
        self.assertEqual(session.fixed_hint, ("owner", 1, 3))
        self.assertEqual(len(wakes), 1)
        event["graph_sequence"] = 2
        session._receive_fixed(NS(data=json.dumps(event)))
        await asyncio.sleep(0)
        self.assertEqual(session.fixed_hint, ("owner", 2, 3))
        del event["persistent_revision"]
        session._receive_fixed(NS(data=json.dumps(event)))
        await asyncio.sleep(0)
        self.assertEqual(session.fixed_hint, ("owner", 2, 100))
        event.update(graph_sequence=3, persistent_revision=0)
        session._receive_fixed(NS(data=json.dumps(event)))
        await asyncio.sleep(0)
        self.assertEqual(session.fixed_hint, ("owner", 3, 0))

    async def test_late_stable_conversion_is_fenced_by_clear_and_owner(self):
        await self.reply(operation("map.create", 1, "preview", 0, name="Preview"))
        old = self.slam.active
        grid = sample(56)
        entered, release = Event(), Event()
        active, maximum = 0, 0

        def convert(message, previous=None):
            nonlocal active, maximum
            active += 1
            maximum = max(maximum, active)
            try:
                if message is grid:
                    entered.set()
                    if not release.wait(5):
                        raise RuntimeError("conversion gate timed out")
                return occupancy_raster(message, previous)
            finally:
                active -= 1

        with patch("minimal_vehicle.mapping.occupancy_raster", convert):
            old.stable_grid = grid
            old.display_changed()
            await until(entered.is_set)
            try:
                for value in (67, 78, 89):
                    old.stable_grid = sample(value)
                    old.display_changed()
                ref = self.mapping.ref.model_dump()
                await self.reply(operation("map.clear", 2, "clear-preview", 1, **ref))
                current = self.slam.active
                current.stable_grid = sample(90)
                current.display_changed()
            finally:
                release.set()
            expected = occupancy_raster(current.stable_grid)
            await until(lambda: self.mapping.raster is not None)
            self.assertEqual(self.mapping.raster.grid_id, expected.grid_id)
            self.assertEqual(maximum, 1)
            self.assertIsNone(old.display_changed)
            self.assertIsNone(self.mapping._saved_fixed)

    async def test_fresh_cell_candidates_update_display_without_stock_save(self):
        await self.reply(operation("map.create", 1, "cells", 0, name="Cells"))
        session = self.slam.active
        session.cell_owner = None
        session.latest = sample(34)
        async with self.mapping._lock:
            await self.mapping._save_latest()
        self.assertIsNone(self.mapping._catalog.entries[self.mapping.ref.map_id].checkpoint_id)
        session.cell_owner = True
        geometry = Geometry(2, 1, 0.03, 0, 0, 0)
        session.stable_grid = CellDisplay(1, 1, geometry, bytes([0, 0]))
        session.display_changed()
        await until(lambda: self.mapping.raster is not None)
        before = self.mapping.raster.grid_id
        session.stable_grid = CellDisplay(1, 2, geometry, bytes([0, 3]))
        session.display_changed()
        await until(lambda: self.mapping.raster.grid_id != before)
        self.assertEqual(self.mapping.raster.version, 2)
        self.assertEqual(self.mapping.raster.tiles, (bytes([0, 3]),))
        manifest = await self.reply(
            frame("map.manifest", 2, {"map_ref": self.mapping.ref.model_dump()})
        )
        self.assertEqual(manifest.data.raster_version, 2)
        async with self.mapping._lock:
            await self.mapping._save_latest()
        self.assertIsNone(self.mapping._catalog.entries[self.mapping.ref.map_id].checkpoint_id)

    async def test_late_cell_conversion_is_fenced_by_clear_and_owner(self):
        await self.reply(operation("map.create", 1, "cells-late", 0, name="Cells"))
        old = self.slam.active
        old.cell_owner = True
        grid = CellDisplay(1, 1, Geometry(2, 1, 0.03, 0, 0, 0), bytes([0, 3]))
        entered, release = Event(), Event()

        def convert(message, previous=None):
            if message is grid:
                entered.set()
                if not release.wait(5):
                    raise RuntimeError("cell conversion gate timed out")
            return cell_raster(message, previous)

        with patch("minimal_vehicle.mapping.cell_raster", convert):
            old.stable_grid = grid
            old.display_changed()
            await until(entered.is_set)
            try:
                ref = self.mapping.ref.model_dump()
                await self.reply(operation("map.clear", 2, "clear-cells-late", 1, **ref))
                current = self.slam.active
                current.cell_owner = True
                current.stable_grid = CellDisplay(1, 1, grid.geometry, bytes([1, 0]))
                current.display_changed()
            finally:
                release.set()
            await until(lambda: self.mapping.raster is not None)
            self.assertEqual(self.mapping.raster.grid_id, cell_raster(current.stable_grid).grid_id)
            self.assertIsNone(old.display_changed)

    def v3_capture(self, prefix, revision=None):
        source = Path(os.environ["MV_CELL_CUT"])
        payload = bytearray(source.with_suffix(".fixed").read_bytes())
        # Vary only the running E in the native fixture. All masks, supports,
        # pixel bytes and their checksum still come from the real C++ cut.
        if revision is not None:
            offset = calcsize("<8sIQQ")
            for _ in range(2):
                (size,) = unpack_from("<I", payload, offset)
                offset += 4 + size
            pack_into("<Q", payload, offset + calcsize("<ddd4qQ"), revision)
        graph, scans = graph_files(prefix)
        graph.write_bytes(b"SDK graph fixture")
        scans.write_bytes(b"SDK scans fixture")
        fixed = prefix.with_suffix(".fixed")
        grid = prefix.with_suffix(".fixed-grid")
        fixed.write_bytes(payload)
        grid.write_bytes(source.with_suffix(".fixed-grid").read_bytes())
        prefix.with_suffix(".fixed-proof").write_bytes(
            b"".join(sha256(p.read_bytes()).digest() for p in (fixed, graph, scans, grid))
        )
        return FixedCapture.read(prefix)

    @unittest.skipUnless(os.getenv("MV_CELL_CUT"), "requires explicitly generated native v3 cut")
    async def test_v3_deadline_coalesces_and_retries_without_more_scans(self):
        await self.reply(operation("map.create", 1, "scheduled", 0, name="Cells"))
        session = self.slam.active
        session.cell_owner = True
        captures = []

        async def capture(prefix):
            revision = session.fixed_hint[2]
            captures.append(revision)
            return self.v3_capture(prefix, revision)

        session.checkpoint = capture
        loop = asyncio.get_running_loop()
        clock = loop.time
        offset = 0
        map_id = self.mapping.ref.map_id
        with (
            patch.object(loop, "slow_callback_duration", float("inf")),
            patch.object(loop, "time", lambda: clock() + offset),
        ):
            session.fixed_hint = ("map", 1, 10)
            session.wake()
            await until(lambda: self.mapping._saved_fixed == ("map", 1, 10))
            first = self.mapping._storage.read_checkpoint(map_id)
            for elapsed, revision in ((1, 11), (20, 12), (28, 13)):
                offset = elapsed
                session.fixed_hint = ("map", 1, revision)
                session.wake()
                await asyncio.sleep(0.015)
            self.assertEqual(captures, [10], "dirty samples bypassed the 30s deadline")
            with sqlite3.connect(self.root / "vehicle.db") as db:
                db.execute("""CREATE TRIGGER reject_scheduled
                              BEFORE UPDATE OF checkpoint_key ON maps
                              BEGIN SELECT RAISE(ABORT, 'fixture failure'); END""")
            with self.assertLogs("minimal_vehicle.mapping", level="ERROR"):
                offset = 31
                await until(lambda: self.mapping.catalog("robot").phase == "failed")
            self.assertEqual(captures, [10, 13])
            self.assertEqual(self.mapping._saved_fixed, ("map", 1, 10))
            self.assertEqual(self.mapping._storage.read_checkpoint(map_id), first)
            with sqlite3.connect(self.root / "vehicle.db") as db:
                db.execute("DROP TRIGGER reject_scheduled")
            offset += 2
            await until(lambda: self.mapping._saved_fixed == ("map", 1, 13))
            self.assertEqual(captures, [10, 13, 13])
            saved = self.mapping._storage.read_checkpoint(map_id)
            self.assertEqual(saved.grid_id, first.grid_id)
            self.assertNotEqual(saved.checkpoint_id, first.checkpoint_id)

            session.fixed_hint = ("map", 1, 14)
            session.wake()
            await asyncio.sleep(0.015)
            ref = self.mapping.ref.model_dump()
            self.assertTrue((await self.reply(operation("map.clear", 2, "clean", 1, **ref))).ok)
            session.wake()
            offset += 35
            await asyncio.sleep(0.015)
            self.assertEqual(captures, [10, 13, 13])
            self.assertIsNone(self.mapping._saved_fixed)
            self.assertIsNone(self.mapping._catalog.entries[map_id].checkpoint_id)

    @unittest.skipUnless(os.getenv("MV_CELL_CUT"), "requires explicitly generated native v3 cut")
    async def test_frozen_v3_save_never_replaces_live_candidate_preview(self):
        await self.reply(operation("map.create", 1, "cell-save", 0, name="Cells"))
        session = self.slam.active
        session.cell_owner = True
        pixels = Path(os.environ["MV_CELL_CUT"]).with_suffix(".fixed-grid").read_bytes()
        captures = []

        async def capture(prefix):
            frozen = self.v3_capture(prefix, session.fixed_hint[2] if captures else None)
            captures.append(frozen)
            return frozen

        session.checkpoint = capture
        entered, release = Event(), Event()
        save = self.mapping._storage.save_fixed

        def blocked(*args, **kwargs):
            entered.set()
            if not release.wait(5):
                raise RuntimeError("v3 install gate timed out")
            return save(*args, **kwargs)

        self.mapping._storage.save_fixed = blocked
        session.fixed_hint = ("map", 1, 1)
        self.mapping._changed.set()
        await until(entered.is_set)
        frozen = captures[0]
        later = frozen.fixed.identity[2] + 1
        try:
            session.fixed_hint = ("map", 1, later)
            session.wake()
            live = bytearray(pixels)
            live[0] = 3
            session.stable_grid = CellDisplay(1, 100, frozen.raster.geometry, bytes(live))
            session.display_changed()
            await until(
                lambda: (
                    self.mapping.raster is not None
                    and self.mapping.raster.grid_id != frozen.raster.grid_id
                )
            )
            displayed = self.mapping.raster
        finally:
            release.set()
        await until(
            lambda: self.mapping._catalog.entries[self.mapping.ref.map_id].checkpoint_id is not None
        )
        self.assertIs(self.mapping.raster, displayed)
        stored = self.mapping._storage.read_checkpoint(self.mapping.ref.map_id)
        self.assertEqual(stored.grid_id, frozen.raster.grid_id)
        self.assertEqual(stored.fixed.payload, frozen.fixed.payload)
        self.assertEqual(self.mapping._saved_fixed, frozen.fixed.identity)
        await until(lambda: self.mapping._save_timer is not None)
        loop = asyncio.get_running_loop()
        clock = loop.time
        with (
            patch.object(loop, "slow_callback_duration", float("inf")),
            patch.object(loop, "time", lambda: clock() + 31),
        ):
            await until(lambda: self.mapping._saved_fixed == ("map", 1, later))
        self.assertEqual(len(captures), 2)
        self.assertIs(self.mapping.raster, displayed)

    async def test_clear_same_identity_fences_reads_samples_and_restart(self):
        await self.reply(operation("map.create", 2, "create", 0, name="Keep name"))
        old = self.slam.active
        old.emit(sample(12))
        await until(lambda: self.mapping.raster is not None)
        old.observation = MappedObservation("old", RobotPosePayload(x=1, y=2, yaw=0))
        before = self.session.snapshot().payload
        self.assertTrue(before.localized)
        ref = (await self.catalog()).selection.map_ref.model_dump()
        raw = json.loads(frame("map.manifest", 3, {"map_ref": ref, "raster_read": {}}))
        raw["raster_owner"] = {
            "epoch": 5,
            "controller_generation": 1,
            "active_controllers": [1],
            "sequence": 1,
        }
        pinned = (await self.reply(json.dumps(raw))).data.raster_page.read_id
        request = operation("map.clear", 4, "clear", 1, **ref)
        self.assertTrue((await self.reply(request)).ok)
        clean = self.slam.active
        self.assertIsNot(clean, old)
        self.assertFalse(old.alive)
        self.assertIsNone(clean.latest)
        self.assertIsNone(self.mapping.raster)
        self.assertIsNone(self.mapping.observation)
        self.assertFalse(self.session.snapshot().payload.localized)
        self.assertIsNone(self.session.snapshot().payload.robot_pose)
        after = await self.catalog()
        self.assertEqual(after.selection.map_ref.model_dump(), ref)
        self.assertEqual(after.entries[0].name, "Keep name")
        self.assertEqual(after.selection.generation, 2)
        with sqlite3.connect(self.root / "vehicle.db") as db:
            self.assertEqual(db.execute("SELECT generation FROM maps").fetchone()[0], 1)
            self.assertIsNone(db.execute("SELECT checkpoint_key FROM maps").fetchone()[0])
        self.assertNotEqual(self.mapping.generation, before.map_generation)
        raw["payload"]["raster_read"] = {"read_id": pinned}
        raw["raster_owner"]["sequence"] = 2
        self.assertFalse((await self.reply(json.dumps(raw))).ok)
        old.emit(sample(99))
        await asyncio.sleep(0.03)
        self.assertIsNone(self.mapping.raster)
        self.assertTrue((await self.reply(request)).ok)
        self.assertIs(self.slam.active, clean)
        self.assertFalse((await self.reply(operation("map.clear", 5, "stale", 1, **ref))).ok)
        self.assertFalse((await self.reply(operation("map.clear", 5, "clear", 2, **ref))).ok)
        self.assertFalse((await self.reply(operation("map.clear", 6, "missing", **ref))).ok)
        self.assertFalse((await self.reply(operation("map.clear", 7, "bool", True, **ref))).ok)
        with sqlite3.connect(self.root / "vehicle.db") as db:
            self.assertEqual(list((self.root / "map-files").iterdir()), [])
            self.assertIsNone(db.execute("SELECT checkpoint_key FROM maps").fetchone()[0])
        await self.close_mapping()
        await self.open_mapping()
        await until(lambda: self.slam.active is not None)
        self.assertIsNone(self.slam.active.latest)
        self.assertIsNone(self.mapping.raster)
        self.assertTrue((await self.reply(request)).ok)
        await self.reply(operation("map.delete", 8, "delete", 2, **ref))
        self.assertEqual((await self.catalog()).entries, [])
        with sqlite3.connect(self.root / "vehicle.db") as db:
            self.assertEqual(list((self.root / "map-files").iterdir()), [])

    async def test_clear_start_failure_is_durable_and_does_not_restore(self):
        await self.reply(operation("map.create", 2, "create", 0, name="A"))
        old = self.slam.active
        old.emit(sample(12))
        await until(lambda: self.mapping.raster is not None)
        ref = (await self.catalog()).selection.map_ref.model_dump()
        request = operation("map.clear", 3, "failed-clear", 1, **ref)

        async def fail(*args):
            raise SlamError("clean start failed")

        with patch.object(self.slam, "start", fail):
            self.assertFalse((await self.reply(request)).ok)
        self.assertFalse(old.alive)
        self.assertIsNone(self.slam.active)
        self.assertIsNone(self.mapping.raster)
        self.assertEqual((await self.catalog()).phase, "failed")
        self.assertEqual((await self.mapping.query("failed-clear"))[0], "failed")
        self.assertFalse((await self.reply(request)).ok)
        self.assertFalse((await self.reply(operation("map.create", 4, "blocked", 2, name="B"))).ok)
        await self.close_mapping()
        await self.open_mapping()
        await until(lambda: self.slam.active is not None)
        self.assertIsNone(self.slam.active.latest)
        self.assertFalse((await self.reply(request)).ok)

    async def test_clear_pending_replay_and_other_target_are_fenced(self):
        await self.reply(operation("map.create", 2, "a", 0, name="A"))
        ref_a = (await self.catalog()).selection.map_ref.model_dump()
        await self.reply(operation("map.create", 3, "b", 1, name="B"))
        ref_b = (await self.catalog()).selection.map_ref.model_dump()
        self.assertFalse(
            (await self.reply(operation("map.clear", 4, "wrong-target", 2, **ref_a))).ok
        )
        self.slam.starting.clear()
        self.slam.gate.clear()
        request = operation("map.clear", 5, "clear-b", 2, **ref_b)
        first = asyncio.create_task(self.reply(request))
        await self.slam.starting.wait()
        duplicate = asyncio.create_task(self.reply(request))
        self.assertEqual((await self.mapping.query("clear-b"))[0], "running")
        self.assertEqual((await self.catalog()).selection.generation, 3)
        self.slam.gate.set()
        self.assertTrue((await first).ok)
        self.assertTrue((await duplicate).ok)
        self.assertEqual((await self.catalog()).selection.generation, 3)
        self.assertEqual((await self.catalog()).selection.map_ref.model_dump(), ref_b)

    async def test_clear_close_exception_quarantines_old_owner(self):
        await self.reply(operation("map.create", 2, "create", 0, name="A"))
        old = self.slam.active
        ref = (await self.catalog()).selection.map_ref.model_dump()

        async def fail():
            raise SlamError("old close failed")

        with (
            patch.object(old, "close", fail),
            patch.object(self.slam, "start", wraps=self.slam.start) as start,
        ):
            self.assertFalse((await self.reply(operation("map.clear", 3, "clear", 1, **ref))).ok)
            self.assertIsNone(self.slam.active)
            old.emit(sample(99))
            await asyncio.sleep(0.03)
            self.assertIsNone(self.mapping.raster)
            self.assertFalse(
                (await self.reply(operation("map.create", 4, "other", 2, name="B"))).ok
            )
            start.assert_not_called()
            self.assertEqual((await self.mapping.query("clear"))[0], "failed")

    async def test_create_switch_stale_callback_replay_and_delete(self):
        self.slam.native = True
        create = operation("map.create", 2, "create-a", 0, name="A")
        self.assertEqual((await self.reply(create)).operation_id, "create-a")
        catalog = await self.catalog()
        ref_a = catalog.selection.map_ref.model_dump()
        self.assertEqual((catalog.selection.generation, catalog.phase), (1, "mapping"))
        self.assertIsNone(self.session.snapshot().payload.map_ref)
        old = self.slam.active
        old.emit(sample(2))
        await until(lambda: self.mapping.raster is not None)
        first = self.session.snapshot().payload
        self.assertEqual(first.map_ref.model_dump(), ref_a)
        read = json.loads(frame("map.manifest", 3, {"map_ref": ref_a, "raster_read": {}}))
        read["raster_owner"] = {
            "epoch": 5,
            "controller_generation": 1,
            "active_controllers": [1],
            "sequence": 1,
        }
        pinned = (await self.reply(json.dumps(read))).data.raster_page.read_id
        self.assertTrue((await self.reply(operation("map.create", 4, "create-b", 1, name="B"))).ok)
        self.assertFalse(old.alive)
        self.assertIsNone(self.session.snapshot().payload.map_grid_id)
        old.emit(sample(3))
        self.slam.active.emit(sample(7))
        await until(lambda: self.mapping.raster is not None)
        self.assertEqual(self.mapping.raster.tiles[-1], bytes([255, 7]))
        a = await self.reply(operation("map.activate", 5, "choose-a", 2, **ref_a))
        self.assertTrue(a.ok)
        self.assertFalse(self.slam.restored_had_fixed)
        restored = self.session.snapshot().payload
        self.assertEqual(restored.map_grid_id, first.map_grid_id)
        self.assertNotEqual(restored.map_generation, first.map_generation)
        read["payload"]["raster_read"] = {"read_id": pinned}
        read["raster_owner"]["sequence"] = 2
        self.assertFalse((await self.reply(json.dumps(read))).ok)
        self.assertTrue((await self.reply(create)).ok)
        self.assertFalse(
            (await self.reply(operation("map.create", 6, "create-a", 3, name="changed"))).ok
        )
        self.assertTrue((await self.reply(operation("map.delete", 7, "delete-a", 3, **ref_a))).ok)
        deleted = await self.catalog()
        self.assertEqual(
            (deleted.selection.generation, deleted.selection.state, deleted.phase),
            (4, "none", "idle"),
        )
        self.assertEqual([entry.name for entry in deleted.entries], ["B"])
        self.assertIsNone(self.session.snapshot().payload.map_ref)
        with sqlite3.connect(self.root / "vehicle.db") as db:
            (count,) = db.execute(
                "SELECT count(*) FROM maps WHERE id = ? AND deleted_at_us IS NULL",
                (ref_a["map_id"],),
            ).fetchone()
        self.assertEqual(count, 0)

    async def test_save_failure_switch_failure_and_restart(self):
        create = operation("map.create", 1, "saved-map", 0, name="Saved")
        self.assertTrue((await self.reply(create)).ok)
        ref = (await self.catalog()).selection.map_ref.model_dump()
        self.slam.active.emit(sample(11))
        await until(lambda: self.mapping.raster is not None)
        first = self.session.snapshot().payload
        self.slam.active.fail_save = True
        with self.assertLogs("minimal_vehicle.mapping", level="ERROR"):
            self.slam.active.emit(sample(22))
            await until(lambda: self.mapping.catalog("robot").phase == "failed")
        self.slam.active.fail_save = False
        with sqlite3.connect(self.root / "vehicle.db") as db:
            db.execute("""
                CREATE TRIGGER fail_checkpoint BEFORE UPDATE OF checkpoint_key ON maps
                BEGIN SELECT RAISE(ABORT, 'fixture write failure'); END
            """)
        with self.assertLogs("minimal_vehicle.mapping", level="ERROR") as logs:
            self.slam.active.emit(sample(23))
            await until(lambda: logs.records)
        with sqlite3.connect(self.root / "vehicle.db") as db:
            db.execute("DROP TRIGGER fail_checkpoint")
        self.assertEqual(self.session.snapshot().payload.map_grid_id, first.map_grid_id)
        self.assertEqual((await self.catalog()).entries[0].version, 1)
        await self.close_mapping()
        await self.open_mapping()
        await until(lambda: self.mapping.raster is not None)
        self.assertTrue((await self.reply(create)).ok)
        queried = await self.reply(operation("operation.query", 3, "saved-map"))
        self.assertEqual((queried.operation_id, queried.status), ("saved-map", "succeeded"))
        self.assertEqual(self.session.snapshot().payload.map_grid_id, first.map_grid_id)
        self.assertTrue((await self.reply(operation("map.create", 4, "other", 1, name="Other"))).ok)
        candidate = self.slam.active
        candidate.emit(sample(33))
        await until(lambda: self.mapping.raster is not None)
        other_grid = self.mapping.raster.grid_id
        self.slam.fail_restore = True
        with self.assertLogs("minimal_vehicle.mapping", level="ERROR"):
            result = await self.reply(operation("map.activate", 5, "failed-restore", 2, **ref))
        self.assertEqual((result.ok, result.status), (False, "failed"))
        self.assertIs(self.slam.active, candidate)
        self.assertEqual((await self.catalog()).selection.generation, 2)
        self.assertEqual(self.session.snapshot().payload.map_grid_id, other_grid)
        self.assertEqual(
            (await self.reply(operation("operation.query", 6, "failed-restore"))).error,
            result.error,
        )
        await self.close_mapping()
        await self.open_mapping()
        repeated = await self.reply(operation("map.activate", 7, "failed-restore", 2, **ref))
        self.assertEqual(repeated.error, result.error)
        self.assertEqual((await self.catalog()).selection.generation, 2)

    async def test_fixed_evidence_with_same_grid_is_saved_and_failed_save_preserves_pair(self):
        self.assertTrue((await self.reply(operation("map.create", 1, "fixed", 0, name="Fixed"))).ok)
        session = self.slam.active
        session.emit(sample(34))
        await until(lambda: self.mapping.raster is not None)
        raster = self.mapping.raster
        map_id = self.mapping.ref.map_id
        first = self.mapping._storage.read_checkpoint(map_id)
        captures = []

        async def save_fixed(prefix):
            captures.append(session.fixed_hint)
            posegraph, scans = graph_files(prefix)
            posegraph.write_bytes(first.posegraph)
            scans.write_bytes(first.scan_data)
            revision = session.fixed_hint[2]
            digest = "a" * 64
            body = (
                pack("<I", 3)
                + b"ref"
                + pack("<I", 64)
                + digest.encode()
                + pack("<ddd4q4Q3I", 0.05, 0, 0, 0, 0, 33, 2, revision, revision, 0, 0, 0, 0, 0)
            )
            payload = pack("<8sIQQ", b"MVFIXED\0", 1, 28 + len(body), 1) + body
            fixed = FixedCheckpoint(
                payload,
                FixedCutProof(
                    1,
                    "ref",
                    digest,
                    sha256(first.posegraph).digest(),
                    sha256(first.scan_data).digest(),
                    sha256(payload).digest(),
                ),
            )
            return FixedCapture(fixed, raster)

        session.checkpoint = save_fixed
        # Block the actual application storage seam, not a replacement save loop.
        entered, release = Event(), Event()
        original_save = self.mapping._storage.save_fixed

        def blocked_save(*args, **kwargs):
            entered.set()
            if not release.wait(5):
                raise RuntimeError("storage gate timed out")
            return original_save(*args, **kwargs)

        self.mapping._storage.save_fixed = blocked_save
        before = self.mapping._catalog.entries[map_id]
        session.fixed_hint = ("ref", 1, 1)
        session.emit(sample(34))
        await until(entered.is_set)
        try:
            session.stable_grid = sample(67)
            session.display_changed()
            preview = await until(
                lambda: self.mapping.raster if self.mapping.raster is not raster else None
            )
            self.assertEqual(self.session.snapshot().payload.map_grid_id, preview.grid_id)
            self.assertEqual(self.mapping._catalog.entries[map_id], before)
            self.assertEqual(self.mapping._storage.read_checkpoint(map_id), first)
            ref = self.mapping.ref.model_dump()
            raw = json.loads(frame("map.manifest", 3, {"map_ref": ref, "raster_read": {}}))
            raw["raster_owner"] = {
                "epoch": 5,
                "controller_generation": 1,
                "active_controllers": [1],
                "sequence": 1,
            }
            manifest = (await self.reply(json.dumps(raw))).data
            self.assertEqual(manifest.grid_id, preview.grid_id)
            pinned = manifest.raster_page.read_id
            tile = json.loads(
                frame(
                    "map.tile",
                    4,
                    {
                        "map_ref": ref,
                        "grid_id": preview.grid_id,
                        "tile_x": 1,
                        "tile_y": 0,
                        "read_id": pinned,
                    },
                )
            )
            tile["raster_owner"] = dict(raw["raster_owner"], sequence=2)
            self.assertEqual((await self.reply(json.dumps(tile))).data.cells[-1], 67)
            session.stable_grid = sample(78)
            session.display_changed()
            await until(lambda: self.mapping.raster is not preview)
            raw["payload"]["raster_read"] = {"read_id": pinned}
            raw["raster_owner"]["sequence"] = 3
            self.assertEqual((await self.reply(json.dumps(raw))).data.grid_id, preview.grid_id)
            preview = self.mapping.raster
            session.emit(sample(99))
        finally:
            release.set()
        await until(lambda: self.mapping._catalog.entries[map_id].version == 2)
        self.mapping._storage.save_fixed = original_save
        for revision in (1, 2):
            session.fixed_hint = ("ref", 1, revision)
            session.emit(sample(34))
            await until(
                lambda revision=revision: (
                    self.mapping._catalog.entries[map_id].version == revision + 1
                )
            )
        saved = self.mapping._storage.read_checkpoint(map_id)
        self.assertIs(self.mapping.raster, preview)
        self.assertEqual(saved.grid_id, raster.grid_id)
        self.assertEqual(saved.fixed.identity, ("ref", 1, 2))
        count = len(captures)
        session._io = NS(loop=asyncio.get_running_loop())
        session._changed = session.wake
        session._store_fixed = lambda identity: SlamSession._store_fixed(session, identity)
        for running in range(3, 101):
            SlamSession._receive_fixed(
                session,
                NS(
                    data=json.dumps(
                        {
                            "kind": "scan",
                            "fixed": True,
                            "reference_generation": "ref",
                            "graph_sequence": 1,
                            "evidence_revision": running,
                            "persistent_revision": 2,
                        }
                    )
                ),
            )
            session.emit(sample(34))
        await asyncio.sleep(0.03)
        self.assertEqual(len(captures), count, "saved content hint was checkpointed again")
        with sqlite3.connect(self.root / "vehicle.db") as db:
            db.execute("""CREATE TRIGGER reject_native BEFORE UPDATE OF checkpoint_key ON maps
                          WHEN NEW.payload_sha256 IS NOT NULL
                          BEGIN SELECT RAISE(ABORT, 'fixture native write failure'); END""")
        with self.assertLogs("minimal_vehicle.mapping", level="ERROR"):
            session.stable_grid = sample(88)
            session.display_changed()
            newer = await until(
                lambda: self.mapping.raster if self.mapping.raster is not preview else None
            )
            session.fixed_hint = ("ref", 1, 3)
            session.emit(sample(34))
            await until(lambda: self.mapping.catalog("robot").phase == "failed")
        self.assertEqual(self.mapping._storage.read_checkpoint(map_id), saved)
        self.assertIs(self.mapping.raster, newer)
        with sqlite3.connect(self.root / "vehicle.db") as db:
            db.execute("DROP TRIGGER reject_native")
        session.emit(sample(34))
        await until(lambda: self.mapping._saved_fixed == ("ref", 1, 3))
        saved = self.mapping._storage.read_checkpoint(map_id)
        self.assertEqual(saved.fixed.identity, ("ref", 1, 3))
        ref = self.mapping.ref.model_dump()
        self.assertTrue((await self.reply(operation("map.create", 2, "other", 1, name="Other"))).ok)
        active = self.slam.active
        active.emit(sample(45))
        old_grid = await until(lambda: self.mapping.raster)
        self.slam.native = True
        with sqlite3.connect(self.root / "vehicle.db") as db:
            db.execute(
                "UPDATE maps SET payload_sha256 = zeroblob(32) WHERE id = ?",
                (map_id,),
            )
        with self.assertLogs("minimal_vehicle.mapping", level="ERROR"):
            failed = await self.reply(operation("map.activate", 3, "corrupt-fixed", 2, **ref))
        self.assertFalse(failed.ok)
        self.assertIs(self.slam.active, active)
        self.assertIs(self.mapping.raster, old_grid)
        self.assertEqual((await self.catalog()).selection.generation, 2)
        with sqlite3.connect(self.root / "vehicle.db") as db:
            durable = db.execute(
                "SELECT checkpoint_key,posegraph_path,scan_data_path FROM maps WHERE id=?",
                (map_id,),
            ).fetchone()
        self.assertEqual(durable[0], saved.checkpoint_id)
        self.assertEqual(
            tuple((self.root / path).read_bytes() for path in durable[1:]),
            (saved.posegraph, saved.scan_data),
        )

    def test_latest_pose_projects_valid_scan_without_a_matching_timestamp(self):
        rotation = NS(x=0, y=0, z=0, w=1)
        base = NS(translation=NS(x=2, y=0), rotation=rotation)
        mount = NS(translation=NS(x=0.25, y=0), rotation=rotation)
        origin = RobotPosePayload(x=0, y=0, yaw=0)
        scan = NS(
            header=NS(stamp=NS(sec=10, nanosec=0), frame_id="laser"),
            angle_min=0.0,
            angle_increment=0.1,
            range_min=0.1,
            range_max=3.0,
            ranges=[1.0],
        )
        io = NS(
            config=NS(odom_frame="odom", base_frame="base"),
            latest_transform=lambda target, frame: {
                ("odom", "base"): base,
                ("base", "laser"): mount,
            }[(target, frame)],
        )
        session = SlamSession.__new__(SlamSession)
        session._source_id = "source"
        session._io = io
        session._sdk_pose = None
        session._map_from_odom = origin
        session._scan = ReceivedScan(1, 20.0, scan)
        session.observation = MappedObservation("source", origin)

        with patch("minimal_vehicle.slam_io.monotonic", return_value=20.2):
            session.update_observation()
        self.assertEqual(session.observation.pose.x, 2)
        self.assertEqual(session.observation.scan.points[0].x, 3.25)
        local_frame, local_points = SlamIO.project_local_scan(
            io, "laser", [ScanPointPayload(x=1, y=0)]
        )
        self.assertEqual(local_frame, "base")
        self.assertEqual(local_points[0].x, 1.25)

        base.translation.x = 4
        with patch("minimal_vehicle.slam_io.monotonic", return_value=20.49):
            session.update_observation()
        self.assertEqual(session.observation.pose.x, 4)
        self.assertEqual(session.observation.scan.points[0].x, 5.25)
        self.assertEqual(session.observation.scan.expires_at, 20.5)

        with patch("minimal_vehicle.slam_io.monotonic", return_value=20.5):
            session.update_observation()
        self.assertEqual(session.observation.pose.x, 4)
        self.assertIsNone(session.observation.scan)

    async def test_snapshot_reuses_fixed_map_scan_deadline_until_switch(self):
        self.assertTrue((await self.reply(operation("map.create", 1, "first", 0, name="First"))).ok)
        previous = self.slam.active
        previous.emit(sample(34))
        await until(lambda: self.mapping.raster is not None)
        previous.observation = MappedObservation(
            "1" * 64,
            RobotPosePayload(x=1.0, y=2.0, yaw=1.0),
            MappedScan(7, 10.0, 1, [ScanPointPayload(x=3.0, y=4.0)]),
        )
        with patch("minimal_vehicle.protocol.time.monotonic", return_value=10.0):
            first = self.session.snapshot().payload
        with patch("minimal_vehicle.protocol.time.monotonic", return_value=10.25):
            repeated = self.session.snapshot().payload
        self.assertEqual(first.scan_points, repeated.scan_points)
        self.assertEqual(
            first.scan_layer.model_dump(exclude={"remaining_s"}),
            repeated.scan_layer.model_dump(exclude={"remaining_s"}),
        )
        self.assertEqual(
            (first.scan_layer.remaining_s, repeated.scan_layer.remaining_s), (0.5, 0.25)
        )
        with patch("minimal_vehicle.protocol.time.monotonic", return_value=10.5):
            expired = self.session.snapshot().payload
        self.assertTrue(expired.localized)
        self.assertIsNone(expired.scan_layer)
        self.assertEqual(expired.scan_points, [])
        self.assertTrue(
            (await self.reply(operation("map.create", 2, "second", 1, name="Second"))).ok
        )
        previous.emit(sample(99))
        self.slam.active.emit(sample(40))
        await until(lambda: self.mapping.raster is not None)
        with patch("minimal_vehicle.protocol.time.monotonic", return_value=10.25):
            switched = self.session.snapshot().payload
        self.assertNotEqual(switched.map_ref, first.map_ref)
        self.assertFalse(switched.localized)
        self.assertIsNone(switched.scan_layer)
        self.assertIsNone(switched.robot_pose)

    async def test_agent_pushes_fresh_local_lidar_between_heartbeats_without_a_map(self):
        telemetry = Telemetry()
        dimensions = VehicleDimensions(length_m=0.62, width_m=0.54)
        scan = NS(
            angle_min=0.0,
            angle_increment=0.1,
            ranges=[1.0],
            range_min=0.1,
            range_max=3.0,
            header=NS(frame_id="laser", stamp=NS(sec=1, nanosec=0)),
        )
        async with SocketPeer() as peer:
            running = asyncio.create_task(
                Agent(
                    peer.url,
                    "robot",
                    "token",
                    self.drive,
                    telemetry=telemetry,
                    vehicle_dimensions=dimensions,
                ).run()
            )
            try:
                initial = (await peer.receive("snapshot"))["payload"]
                self.assertIsNone(initial["map_ref"])
                self.assertEqual(initial["vehicle_dimensions"], dimensions.model_dump())

                started = monotonic()
                telemetry.observe_scan(scan)
                report = (await peer.receive("snapshot", timeout=0.24))["payload"]
                self.assertLess(monotonic() - started, 0.24)
                self.assertEqual(peer.heartbeats, 1)
                self.assertEqual(
                    report["local_observations"]["lidar"]["points"], [{"x": 1, "y": 0}]
                )
                self.assertLessEqual(report["local_observations"]["lidar"]["remaining_s"], 0.5)
            finally:
                running.cancel()
                await asyncio.gather(running, return_exceptions=True)

    async def test_agent_heartbeat_and_manual_continue_during_slow_slam(self):
        telemetry = Telemetry()
        telemetry.observe_scan(
            NS(
                angle_min=0.0,
                angle_increment=1.0,
                ranges=[2.0],
                range_min=0.1,
                range_max=5.0,
                header=NS(frame_id="laser", stamp=NS(sec=1, nanosec=0)),
            )
        )
        self.slam.gate.clear()
        async with SocketPeer() as peer:
            with patch("minimal_vehicle.agent.HEARTBEAT_INTERVAL_SECONDS", 0.05):
                running = asyncio.create_task(
                    Agent(
                        peer.url,
                        "robot",
                        "token",
                        self.drive,
                        telemetry=telemetry,
                        mapping=self.mapping,
                    ).run()
                )
                try:
                    await peer.connected.wait()
                    snapshot = (await peer.receive("snapshot"))["payload"]
                    self.assertIsNone(snapshot["map_ref"])
                    self.assertEqual(snapshot["local_observations"]["lidar"]["frame"], "laser")
                    await peer.send(operation("map.create", 1, "slow", 0, name="Slow"))
                    await asyncio.wait_for(self.slam.starting.wait(), 2)
                    await peer.send(operation("operation.query", 2, "slow"))
                    self.assertEqual(
                        (await peer.receive("response"))["payload"]["status"], "running"
                    )
                    heartbeats = peer.heartbeats
                    await peer.send(frame("control.acquire", 3))
                    identifier = (await peer.receive("response"))["payload"]["data"]["authority_id"]
                    await peer.send(intent(4, identifier))
                    await until(lambda: self.drive.velocity == Velocity(1.0, 0.0))
                    await until(lambda: peer.heartbeats >= heartbeats + 2)
                    self.slam.gate.set()
                    self.assertTrue((await peer.receive("response"))["payload"]["ok"])
                finally:
                    self.slam.gate.set()
                    running.cancel()
                    await asyncio.gather(running, return_exceptions=True)


class SocketPeer:
    """Local cloud-shaped relay with the real shared heartbeat and JSON interface."""

    def __init__(self):
        self.connected = asyncio.Event()
        self.queue = asyncio.Queue()
        self.heartbeats = 0

    async def __aenter__(self):
        def handshake(connection, request, response):
            response.headers["x-connection-epoch"] = "5"
            return response

        self.server = await serve(self.handle, "127.0.0.1", 0, process_response=handshake)
        self.url = f"ws://127.0.0.1:{self.server.sockets[0].getsockname()[1]}/ws/agent"
        return self

    async def __aexit__(self, *exc):
        self.server.close()
        await self.server.wait_closed()

    async def handle(self, socket):
        self.socket = socket
        self.connected.set()
        async for message in socket:
            payload = json.loads(message)
            if payload["type"] == "heartbeat.request":
                payload["type"] = "heartbeat.reply"
                payload["server_time"] = payload["sent_at"]
                self.heartbeats += 1
                await socket.send(json.dumps(payload))
            else:
                await self.queue.put(payload)

    async def send(self, value):
        await self.socket.send(value)

    async def receive(self, kind, predicate=lambda _: True, timeout=10):
        async def next_request():
            while True:
                value = await self.queue.get()
                if value["type"] == kind and predicate(value):
                    validate_frame(json.dumps(value).encode(), "robot")
                    return value

        return await asyncio.wait_for(next_request(), timeout)


class PerformanceTests(unittest.TestCase):
    def test_visible_cpu_deltas_memory_and_missing_counters(self):
        from minimal_vehicle.performance import Performance

        with tempfile.TemporaryDirectory() as temp:
            proc = Path(temp)
            stat = proc / "stat"
            meminfo = proc / "meminfo"
            stat.write_text("cpu 10 0 20 60 10 0 0 0 5 0\ncpu0 0\ncpu1 0\nintr 0\n")
            meminfo.write_text("MemTotal: 1000 kB\nMemAvailable: 400 kB\n")
            performance = Performance(proc)
            first = performance.sample()
            self.assertIsNone(first.cpu_percent)
            self.assertEqual(first.cpu_count, 2)
            self.assertEqual(first.memory_total_bytes, 1024000)
            self.assertEqual(first.memory_used_bytes, 614400)
            stat.write_text("cpu 20 0 30 65 15 0 0 0 8 0\ncpu0 0\ncpu1 0\n")
            second = performance.sample()
            self.assertAlmostEqual(second.cpu_percent, 100 * 20 / 30)
            self.assertEqual(
                (second.sequence, second.scope, second.modules), (2, "procfs_visible", [])
            )
            stat.unlink()
            meminfo.write_text("MemTotal: 1000 kB\n")
            missing_cpu = performance.sample()
            self.assertIsNone(missing_cpu.cpu_percent)
            self.assertIsNone(missing_cpu.memory_used_bytes)
            meminfo.unlink()
            self.assertIsNone(performance.sample())


@unittest.skipUnless(
    os.environ.get("MINIMAL_VEHICLE_ROS_TEST") == "1", "requires isolated ROS 2 Humble"
)
class HumbleMappingTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_sdk_create_checkpoint_restore_clear_and_delete(self):
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import Odometry
        from rclpy.context import Context
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage

        context = Context()
        rclpy.init(context=context)
        node = rclpy.create_node("minimal_vehicle_slam_fixture", context=context)
        static_tf = node.create_publisher(
            TFMessage,
            "/mv_test/tf_static",
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        dynamic_tf = node.create_publisher(TFMessage, "/mv_test/tf", 10)
        scans = node.create_publisher(LaserScan, "/mv_test/scan", qos_profile_sensor_data)
        odometry = node.create_publisher(Odometry, "/mv_test/odom", qos_profile_sensor_data)
        laser_mount = TransformStamped()
        laser_mount.header.frame_id = "fixture_base"
        laser_mount.child_frame_id = "fixture_laser"
        laser_mount.transform.translation.x = 0.25
        laser_mount.transform.rotation.z = -math.sin(math.pi / 4)
        laser_mount.transform.rotation.w = math.cos(math.pi / 4)
        static_tf.publish(TFMessage(transforms=[laser_mount]))
        position_x = 0.0

        async def publish():
            while True:
                stamp = node.get_clock().now().to_msg()
                transform = TransformStamped()
                transform.header.stamp = stamp
                transform.header.frame_id = "fixture_odom"
                transform.child_frame_id = "fixture_base"
                transform.transform.rotation.z = math.sin(math.pi / 4)
                transform.transform.rotation.w = math.cos(math.pi / 4)
                transform.transform.translation.x = position_x
                dynamic_tf.publish(TFMessage(transforms=[transform]))
                scan = LaserScan()
                scan.header.stamp = stamp
                scan.header.frame_id = "fixture_laser"
                scan.angle_min = -math.pi
                scan.angle_increment = math.tau / 180
                scan.angle_max = -math.pi + 179 * scan.angle_increment
                scan.range_min = 0.05
                scan.range_max = 8.0
                scan.ranges = [
                    1.4 + 0.5 * position_x + 0.3 * math.cos(i * math.tau / 180 * 3)
                    for i in range(180)
                ]
                scans.publish(scan)
                odom = Odometry()
                odom.header.stamp = stamp
                odom.header.frame_id = "fixture_odom"
                odom.child_frame_id = "fixture_base"
                odom.pose.pose.position.x = position_x
                odom.pose.pose.orientation.w = 1.0
                odometry.publish(odom)
                await asyncio.sleep(0.12)

        def require_task_running(task):
            if task.done():
                task.result()

        publisher = asyncio.create_task(publish())
        try:
            with tempfile.TemporaryDirectory() as temp:
                root = Path(temp)
                config = {
                    "scan_topic": "/mv_test/scan",
                    "odom_topic": "/mv_test/odom",
                    "twist_topic": "/mv_test/cmd",
                    "scan_sectors": {
                        "yaw_offset_rad": 0.0,
                        "front_half_angle_rad": 0.3,
                        "rear_half_angle_rad": 0.3,
                    },
                    "driving": dict(
                        low_linear_mps=0.2,
                        high_linear_mps=0.5,
                        low_angular_rps=0.5,
                        high_angular_rps=1.0,
                        reverse_linear_mps=0.2,
                    ),
                    "mapping": dict(
                        storage_path="maps",
                        map_frame="fixture_map",
                        odom_frame="fixture_odom",
                        base_frame="fixture_base",
                        tf_static_topic="/mv_test/tf_static",
                        tf_topic="/mv_test/tf",
                        map_update_interval=0.3,
                        service_timeout=10.0,
                    ),
                }
                async with SocketPeer() as peer:
                    vehicle = asyncio.create_task(
                        run_vehicle(config, peer.url, "robot", "test", root / "drive.json")
                    )
                    try:
                        empty = await peer.receive(
                            "snapshot",
                            lambda msg: (
                                msg["payload"].get("local_observations", {}).get("odometry")
                                and msg["payload"]["local_observations"]
                                .get("lidar", {})
                                .get("frame")
                                == "fixture_base"
                            ),
                        )
                        self.assertIsNone(empty["payload"]["map_ref"])
                        self.assertEqual(
                            empty["payload"]["local_observations"]["odometry"]["frame"],
                            "fixture_odom",
                        )
                        self.assertEqual(
                            empty["payload"]["local_observations"]["lidar"]["frame"],
                            "fixture_base",
                        )
                        await peer.send(operation("map.create", 1, "real-map", 0, name="Humble"))
                        self.assertTrue((await peer.receive("response"))["payload"]["ok"])
                        live = await peer.receive(
                            "snapshot", lambda msg: msg["payload"].get("map_grid_id"), timeout=18
                        )
                        ref = live["payload"]["map_ref"]
                        grid_id = live["payload"]["map_grid_id"]
                        await peer.send(frame("map.catalog", 2))
                        catalog = (await peer.receive("response"))["payload"]["data"]
                        self.assertEqual(catalog["entries"][0]["version"], 1)
                        self.assertTrue(catalog["entries"][0]["checkpoint_id"])
                        await peer.send(frame("map.manifest", 3, {"map_ref": ref}))
                        manifest = (await peer.receive("response"))["payload"]["data"]
                        self.assertEqual(
                            (manifest["grid_id"], manifest["tile_size"]), (grid_id, 32)
                        )
                        self.assertFalse(manifest.get("display_only", False))
                        self.assertFalse(manifest.get("navigation_ready", False))
                        await peer.send(
                            frame(
                                "map.tile",
                                4,
                                {
                                    "map_ref": ref,
                                    "grid_id": grid_id,
                                    "tile_x": 0,
                                    "tile_y": 0,
                                },
                            )
                        )
                        tile = (await peer.receive("response"))["payload"]["data"]
                        self.assertEqual(len(tile["cells"]), tile["width"] * tile["height"])
                        with sqlite3.connect(root / "vehicle.db") as db:
                            graph_path, scan_path = db.execute(
                                "SELECT posegraph_path,scan_data_path FROM maps "
                                "WHERE checkpoint_key IS NOT NULL"
                            ).fetchone()
                        graph_bytes, scan_bytes = (
                            (root / config["mapping"]["storage_path"] / path).stat().st_size
                            for path in (graph_path, scan_path)
                        )
                        self.assertGreater(min(graph_bytes, scan_bytes), 0)
                        samples = []
                        for _ in range(5):
                            report = await peer.receive(
                                "snapshot", lambda msg: msg["payload"].get("scan_layer"), timeout=3
                            )
                            payload = report["payload"]
                            self.assertTrue(payload["localized"])
                            self.assertEqual(payload["map_grid_id"], grid_id)
                            self.assertAlmostEqual(
                                payload["robot_pose"]["yaw"], math.pi / 2, places=5
                            )
                            self.assertAlmostEqual(payload["scan_points"][0]["x"], -1.7, places=5)
                            self.assertAlmostEqual(payload["scan_points"][0]["y"], 0.25, places=5)
                            self.assertLessEqual(payload["scan_layer"]["remaining_s"], 0.5)
                            samples.append(payload)
                        self.assertLess(
                            samples[-1]["collected_at"] - samples[0]["collected_at"], 1.5
                        )
                        self.assertIsNotNone(samples[-1]["performance"]["cpu_percent"])
                        self.assertGreater(samples[-1]["performance"]["memory_total_bytes"], 0)
                    finally:
                        require_task_running(vehicle)
                        vehicle.cancel()
                        (result,) = await asyncio.gather(vehicle, return_exceptions=True)
                        self.assertIsInstance(result, asyncio.CancelledError)

                # Confirm SDK rendering during restore with no scan input at all.
                publisher.cancel()
                await asyncio.gather(publisher, return_exceptions=True)
                async with SocketPeer() as peer:
                    vehicle = asyncio.create_task(
                        run_vehicle(config, peer.url, "robot", "test", root / "drive.json")
                    )
                    try:
                        restored = await peer.receive(
                            "snapshot", lambda msg: msg["payload"].get("map_grid_id"), timeout=16
                        )
                        self.assertEqual(restored["payload"]["map_ref"], ref)
                        self.assertEqual(restored["payload"]["map_grid_id"], grid_id)
                        self.assertFalse(restored["payload"]["localized"])
                        self.assertNotIn("scan_layer", restored["payload"])
                        await peer.send(operation("operation.query", 1, "real-map"))
                        self.assertEqual(
                            (await peer.receive("response"))["payload"]["status"], "succeeded"
                        )
                        publisher = asyncio.create_task(publish())
                        await asyncio.sleep(0.8)
                        position_x = 1.2
                        changed = await peer.receive(
                            "snapshot",
                            lambda msg: msg["payload"].get("map_grid_id") not in {None, grid_id},
                            timeout=14,
                        )
                        self.assertEqual(changed["payload"]["map_ref"], ref)
                        self.assertEqual(
                            changed["payload"]["map_generation"],
                            restored["payload"]["map_generation"],
                        )
                        publisher.cancel()
                        await asyncio.gather(publisher, return_exceptions=True)
                        await peer.send(operation("map.clear", 2, "real-clear", 1, **ref))
                        self.assertTrue((await peer.receive("response"))["payload"]["ok"])
                        await peer.send(frame("map.catalog", 3))
                        cleared = (await peer.receive("response"))["payload"]["data"]
                        self.assertEqual(cleared["selection"]["map_ref"], ref)
                        self.assertEqual(cleared["selection"]["generation"], 2)
                        self.assertIsNone(cleared["entries"][0]["checkpoint_id"])
                        self.assertEqual(cleared["entries"][0]["name"], "Humble")
                        with sqlite3.connect(root / "vehicle.db") as db:
                            self.assertEqual(
                                db.execute(
                                    "SELECT count(*) FROM maps WHERE checkpoint_key IS NOT NULL"
                                ).fetchone()[0],
                                0,
                            )
                        checkpoint_dir = root / config["mapping"]["storage_path"] / "map-files"
                        self.assertEqual(list(checkpoint_dir.iterdir()), [])
                        empty = await peer.receive(
                            "snapshot", lambda msg: msg["payload"]["map_ref"] is None
                        )
                        self.assertFalse(empty["payload"]["localized"])
                        self.assertNotIn("robot_pose", empty["payload"])
                        publisher = asyncio.create_task(publish())
                        rebuilt = await peer.receive(
                            "snapshot",
                            lambda msg: (
                                msg["payload"].get("map_generation")
                                not in {None, changed["payload"]["map_generation"]}
                            ),
                            timeout=18,
                        )
                        self.assertEqual(rebuilt["payload"]["map_ref"], ref)
                        await peer.send(operation("map.delete", 4, "real-delete", 2, **ref))
                        self.assertTrue((await peer.receive("response"))["payload"]["ok"])
                        await peer.send(frame("map.catalog", 5))
                        catalog = (await peer.receive("response"))["payload"]["data"]
                        self.assertEqual(
                            (catalog["selection"]["state"], catalog["entries"]), ("none", [])
                        )
                        empty = await peer.receive(
                            "snapshot", lambda msg: msg["payload"]["map_ref"] is None
                        )
                        self.assertNotIn("scan_layer", empty["payload"])
                        self.assertNotIn("robot_pose", empty["payload"])
                    finally:
                        require_task_running(vehicle)
                        vehicle.cancel()
                        (result,) = await asyncio.gather(vehicle, return_exceptions=True)
                        self.assertIsInstance(result, asyncio.CancelledError)
        finally:
            publisher.cancel()
            await asyncio.gather(publisher, return_exceptions=True)
            node.destroy_node()
            rclpy.try_shutdown(context=context)
