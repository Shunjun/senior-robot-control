import asyncio
import inspect
import json
import math
import os
import shutil
import sqlite3
import tempfile
import unittest
from array import array
from contextlib import contextmanager
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from struct import calcsize, pack, pack_into, unpack_from
from threading import Event
from time import monotonic
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np
from senior_contracts.snapshot import RobotPosePayload, VehicleDimensions
from senior_contracts.wire import serialize_envelope, validate_frame
from test_agent import frame, intent
from websockets.asyncio.server import serve

from minimal_vehicle.agent import Agent, run_vehicle
from minimal_vehicle.drive import Drive, DriveConfig, Velocity
from minimal_vehicle.map_storage import MapStorage, Receipt, graph_files
from minimal_vehicle.mapping import Mapping
from minimal_vehicle.navigation import Navigation
from minimal_vehicle.observation_journal import JournalConflict, ObservationJournal
from minimal_vehicle.protocol import ControlSession
from minimal_vehicle.raster import CellDisplay, Geometry, cell_raster
from minimal_vehicle.slam_io import (
    MappedObservation,
    MappedScan,
    ReceivedScan,
    SealedObservations,
    SlamError,
    SlamIO,
    SlamSession,
    occupancy_raster,
)
from minimal_vehicle.stable_checkpoint import (
    RECORD_HEADER,
    FixedCapture,
    FixedCheckpoint,
    FixedCutProof,
    observation_metadata,
)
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
        self.first_pose = RobotPosePayload(x=0, y=0, yaw=0)
        self.alive = True
        self.fail_save = False
        self.pending_serialization = None
        self.journal_poisoned = False
        self.fixed_hint = None
        self.restored_fixed = None
        self.cell_owner = False

    def emit(self, message):
        self.latest = message
        self.wake()

    async def resume_journal(self, map_id, generation, prefix, cut, last_record, batches):
        assert prefix is None and not batches and cut is None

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
        self.raster = cell_raster(CellDisplay(1, 1, Geometry(1, 1, 0.03, 0, 0, 0), bytes(1)))

    def fixed(self, sequence):
        def string(value):
            return pack("<I", len(value)) + value

        digest = b"a" * 64
        name = b"reference"
        # Empty native record with a one-cell extent. The C++ replay separately
        # checks real serialized members and performs native reconstruction.
        metadata = string(name) + string(digest) + pack("<d", 0.03)
        body = pack("<ddqqqqQQQQI", 0.0, 0.0, 0, 0, 1, 1, 0, 0, 0, 0xAF63BD4C8601B7DF, 1)
        body += string(b"a") + pack("<dddII", 0.0, 0.0, 0.0, 0, 0)
        payload = pack("<8sIQQ", b"MVFIXED\0", 3, 28 + len(metadata) + len(body), sequence)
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

    def test_initial_home_is_atomic_and_never_backfills_a_saved_map(self):
        p = RobotPosePayload(x=1, y=2, yaw=0.3)
        p2 = RobotPosePayload(x=9, y=8, yaw=0.7)
        fixed = self.fixed(1)
        with self.assertRaisesRegex(RuntimeError, "rollback"):
            self.storage.save_fixed(
                "a",
                self.raster,
                self.prefix,
                fixed,
                expected_checkpoint_id=None,
                expected_generation=1,
                initial_home=p,
                before_commit=lambda: (_ for _ in ()).throw(RuntimeError("rollback")),
            )
        catalog = self.storage.open()
        self.assertIsNone(catalog.entries["a"].checkpoint_id)
        self.assertEqual(catalog.homes["a"], (None, 0))
        self.storage.save("a", self.raster, self.prefix, expected_generation=1, initial_home=p)
        self.storage.save("a", self.raster, self.prefix, expected_generation=1, initial_home=p2)
        self.assertEqual(MapStorage(self.root).open().homes["a"], (p, 1))
        with self.storage.database.connect(write=True) as db:
            db.execute("UPDATE maps SET home_x=NULL,home_y=NULL,home_yaw=NULL,home_revision=0")
        self.storage.save("a", self.raster, self.prefix, expected_generation=1, initial_home=p2)
        self.assertEqual(self.storage.open().homes["a"], (None, 0))

    def test_home_edits_and_clear_are_fenced_and_isolate_maps(self):
        p = RobotPosePayload(x=1, y=2, yaw=0.3)
        self.storage.set_home("a", p, Receipt("home-a", "home", 1), expected_revision=0)
        self.storage.change("b", Receipt("create-b", "create", 2), create=("b", "B"))
        with self.assertRaisesRegex(ValueError, "selection"):
            self.storage.set_home("a", p, Receipt("late-a", "home", 1), expected_revision=1)
        self.assertEqual(self.storage.open().homes["b"], (None, 0))
        self.storage.change("a", Receipt("select-a", "select", 3))
        self.assertEqual(self.storage.open().homes["a"], (p, 1))
        self.storage.clear("a", Receipt("clear-a", "clear", 4), expected_generation=3)
        self.assertEqual(self.storage.open().homes["a"], (None, 2))
        with self.assertRaisesRegex(ValueError, "revision"):
            self.storage.set_home("a", p, Receipt("stale", "home", 4), expected_revision=1)
        self.storage.save("a", self.raster, self.prefix, expected_generation=4, initial_home=p)
        self.assertEqual(self.storage.open().homes["a"], (p, 3))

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

    def test_current_receipt_rejects_historical_format_or_wrong_graph(self):
        fixed = self.fixed(1)
        for version in (1, 2):
            payload = fixed.payload[:8] + pack("<I", version) + fixed.payload[12:]
            with self.assertRaisesRegex(ValueError, "unsupported version"):
                replace(fixed, payload=payload).validate(
                    self.graph.read_bytes(), self.scan.read_bytes()
                )
        with self.assertRaisesRegex(ValueError, "graph files"):
            fixed.validate(b"wrong graph", self.scan.read_bytes())
        with self.assertRaisesRegex(ValueError, "checksum"):
            replace(fixed, payload=fixed.payload[:-1] + b"!").validate(
                self.graph.read_bytes(), self.scan.read_bytes()
            )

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
        changed_raster = self.raster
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


@unittest.skipUnless(
    os.getenv("MV_NATIVE_RUNTIME_FIXTURE"), "requires captured Humble runtime cuts and journal"
)
class JournalRecoveryTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)
        self.fixture = Path(os.environ["MV_NATIVE_RUNTIME_FIXTURE"])
        self.source = self.fixture / "A-baseline"
        self.frozen = FixedCapture.read(self.source, journal=True)
        self.batch = SealedObservations.decode(
            json.dumps(json.loads((self.fixture / "durable-batches.json").read_bytes())[0])
        )
        meta = observation_metadata(self.batch.records[-1], self.batch.last)
        self.map_id, self.generation = meta["map_id"], meta["content_generation"]
        self.storage = MapStorage(self.root)
        self.storage.open()
        self.catalog = self.storage.change(
            self.map_id, Receipt("create", "create", 1), create=(self.map_id, "Map")
        )
        with self.storage._connect(write=True) as db:
            db.execute("UPDATE maps SET generation=? WHERE id=?", (self.generation, self.map_id))
        self.log = self.storage.open_journal(self.map_id)
        self.log.append(1, self.batch.records)
        self.ops = []

    def save_baseline(self):
        cut = self.frozen.journal_cut
        self.catalog = self.storage.save_fixed(
            self.map_id,
            self.frozen.raster,
            self.source,
            self.frozen.fixed,
            expected_checkpoint_id=None,
            expected_generation=1,
            observation_cut=self.log.synced_cut(cut.watermark),
            observation_context=cut.bind_record(self.batch.records[cut.watermark - 1]),
        )

    def mapping_with_peer(self, *, stale=False, state_fault=None):
        # Use the actual command publisher/state-query adapter. The transport returns
        # the native wire shape; archive, journal, graph staging and all replay bytes are real.
        session = SlamSession.__new__(SlamSession)
        session._closed = False
        session._process = NS(returncode=None)
        session._forwarding = True
        session._result_event = asyncio.Event()
        session.restored_fixed = None
        session.cell_owner = None
        session.journal_poisoned = False
        session.journal_owner = None
        session.fixed_hint = None
        session.display_changed = None
        frontier = 0
        stream = "00000000-0000-4000-8000-000000000001"
        ref = "fresh-reference"
        result = None

        self.commands = []
        self.state_queries = []
        self.pending_states = set()

        def publish(message):
            nonlocal result, frontier, stream, ref
            cmd = json.loads(message.data)
            self.commands.append(cmd)
            if len(self.commands) > 1 and cmd == self.commands[-2]:
                return
            op = cmd["op"]
            self.ops.append(op)
            self.assertFalse(session._forwarding)
            if op == "restore":
                self.assertEqual(
                    (cmd["map_id"], cmd["content_generation"]), (self.map_id, self.generation)
                )
                if cmd["prefix"]:
                    self.assertEqual(cmd["cut"], json.loads(self.frozen.journal_cut.receipt))
                    prefix = Path(cmd["prefix"])
                    self.assertNotIn(self.root, prefix.parents)
                    for ext in (".posegraph", ".data", ".fixed", ".runtime"):
                        self.assertEqual(
                            prefix.with_suffix(ext).read_bytes(),
                            self.source.with_suffix(ext).read_bytes(),
                        )
                    for ext in (".fixed-proof", ".fixed-grid"):
                        shutil.copyfile(self.source.with_suffix(ext), prefix.with_suffix(ext))
                    prefix.with_suffix(".restored").write_bytes(b"fixed")
                    frontier = self.frozen.journal_cut.watermark
                    stream = self.batch.owner
                    ref = self.frozen.fixed.identity[0]
            elif op == "replay":
                self.assertEqual(cmd["batch_sha256"], self.batch.digest)
                self.assertEqual(
                    [r["sequence"] for r in cmd["records"]], list(range(1, self.batch.last + 1))
                )
                self.assertEqual(
                    tuple(bytes.fromhex(r["payload_hex"]) for r in cmd["records"]),
                    self.batch.records,
                )
                frontier = self.batch.last
                stream = self.batch.owner
                ref = self.frozen.fixed.identity[0]
            else:
                self.fail("replay must remain read-only until localization")
            state = dict(
                version=1,
                mode="replay",
                cell_owner=True,
                poisoned=False,
                map_id=self.map_id,
                content_generation=self.generation,
                owner_id=stream,
                reference_generation=ref,
                assigned=frontier,
                completed=frontier,
                acked=frontier,
                last_result=None,
            )
            result = dict(
                request_id="old-id" if stale else cmd["request_id"],
                success=state_fault != "rejected",
                error="fixture rejection" if state_fault == "rejected" else "",
                state=state,
            )
            if (
                op != "restore" or stale
            ):  # Lost result for restore must be recovered by journal/state.
                session._receive_result(NS(data=json.dumps(result)))

        def query(_request):
            self.assertFalse(self.pending_states, "overlapping state queries")
            pending = asyncio.get_running_loop().create_future()
            self.pending_states.add(pending)
            self.state_queries.append(session._request_id)
            if state_fault == "drop_all" or (
                state_fault == "drop_first" and len(self.state_queries) == 1
            ):
                return pending  # DDS never delivers this response.
            current = dict(result["state"], last_result=result)
            if state_fault == "changed":
                current["assigned"] += 1
            pending.set_result(
                NS(success=state_fault != "query_failed", message=json.dumps(current))
            )
            return pending

        session._state = NS(
            service_is_ready=lambda: True,
            call_async=query,
            remove_pending_request=self.pending_states.remove,
        )

        async def start(graph, changed):
            self.assertIsNone(graph)
            session._changed = changed
            return session

        async def close():
            session._closed = True

        session.close = close
        session._io = NS(
            loop=asyncio.get_running_loop(),
            config=NS(service_timeout=0.4 if stale or state_fault == "drop_all" else 2),
            string_type=lambda **kw: NS(**kw),
            trigger_type=NS(Request=lambda: None),
        )
        session._command = NS(get_subscription_count=lambda: 1, publish=publish)
        return Mapping(
            self.storage, NS(native=True, start=start, active=None), self.catalog
        ), session

    async def test_crossing_batch_and_next_real_source(self):
        self.save_baseline()
        before = self.storage.read_checkpoint(self.map_id)
        mapping, session = self.mapping_with_peer(state_fault="drop_first")
        candidate, raster, writer = await mapping._start(self.map_id, True)
        self.assertTrue(session._recovering_pose)
        # Feed the pre-recorded live batch only after simulating confirmation.
        session._recovering_pose = False
        mapping._select(self.catalog, candidate, raster, writer)
        self.assertEqual(self.ops, ["restore", "replay"])
        ids = [command["request_id"] for command in self.commands]
        self.assertEqual(self.state_queries, [ids[0], *ids])
        self.assertFalse(self.pending_states)
        self.assertFalse(session._forwarding)
        self.assertEqual(session.journal_owner, self.batch.owner)
        self.assertEqual((writer.committed_w, writer.next_source), (15, 60))
        self.assertEqual(self.storage.read_checkpoint(self.map_id), before)
        # The native run produced the next real source after replaying through 59.
        native_log = ObservationJournal(
            self.fixture, self.map_id, self.generation, max_bytes=64 << 20
        )
        (record,) = native_log.read_after(59)
        new_meta = observation_metadata(record.payload, 60)
        self.assertNotEqual(new_meta["backend_boot_id"], new_meta["owner_id"])
        proof = sha256(
            pack("<QI", record.sequence, len(record.payload)) + record.payload
        ).hexdigest()
        batch = SealedObservations.decode(
            json.dumps(
                dict(
                    version=1,
                    owner_id=self.batch.owner,
                    first_sequence=60,
                    last_sequence=60,
                    batch_sha256=proof,
                    records=[dict(sequence=60, payload_hex=record.payload.hex())],
                )
            )
        )
        session.drain_observations = lambda: asyncio.sleep(0, result=batch)
        acks = []
        session.acknowledge_observations = acks.append
        with patch(
            "minimal_vehicle.observation_journal.sync_directory", side_effect=OSError("sync")
        ):
            with self.assertRaises(OSError):
                await mapping._drain_batch(writer)
        self.assertEqual(acks, [])
        # Retrying pre-crash cleanup at W15 fsyncs the existing batch 60.
        # Its bytes are now durable, but we have not cached the seal for a lost ACK.
        async with mapping._lock, mapping._journal_lock:
            await mapping._verify_commit(writer)
        self.assertEqual(writer.log.committed_through, 60)
        self.assertEqual(self.log.read_after(59), (record,))

        # Publish the native W60 cut through the ordinary mapping writer.
        async def capture(prefix):
            for suffix in (
                ".posegraph",
                ".data",
                ".fixed",
                ".fixed-grid",
                ".fixed-proof",
                ".journal-cut",
                ".runtime",
            ):
                shutil.copyfile(
                    (self.fixture / "D-live").with_suffix(suffix), prefix.with_suffix(suffix)
                )
            return FixedCapture.read(prefix, journal=True)

        session.checkpoint = capture
        session.pending_serialization = None
        mapping._save_not_before = 0
        await mapping._save_latest()
        after = self.storage.read_checkpoint(self.map_id)
        self.assertEqual(after.observation_cut.watermark, 60)
        self.assertNotEqual(after.checkpoint_id, before.checkpoint_id)
        await mapping._drain_batch(writer)
        self.assertEqual(acks, [60])
        async with mapping._lock, mapping._journal_lock:
            await mapping._verify_commit(writer)
        self.assertEqual(list(writer.log.directory.glob("*.batch")), [])
        await mapping._drain_batch(writer)
        self.assertEqual(acks, [60, 60])
        self.assertEqual(self.storage.open_journal(self.map_id, 60).committed_through, 60)

    async def test_reopened_cut_retries_readback_and_collection_without_new_sources(self):
        # Model a kill after the SQLite pointer commits but before its covered batch is removed.
        self.source = self.fixture / "final-W15-tail"
        self.frozen = FixedCapture.read(self.source, journal=True)
        self.save_baseline()
        mapping, session = self.mapping_with_peer()
        candidate, raster, writer = await mapping._start(self.map_id, True)
        self.assertTrue(session._recovering_pose)
        # Feed the pre-recorded live batch only after simulating confirmation.
        session._recovering_pose = False
        mapping._select(self.catalog, candidate, raster, writer)
        deadline = mapping._save_not_before
        (batch,) = writer.log.directory.glob("*.batch")
        session.journal_owner = "00000000-0000-4000-8000-000000000002"
        async with mapping._lock, mapping._journal_lock:
            with self.assertRaisesRegex(SlamError, "different observation owner"):
                await mapping._verify_commit(writer)
        self.assertTrue(batch.exists())
        session.journal_owner = self.batch.owner
        key = self.catalog.entries[self.map_id].checkpoint_id
        runtime = self.root / "map-files" / key / "map.runtime"
        original = runtime.read_bytes()
        runtime.write_bytes(bytes([original[0] ^ 1]) + original[1:])
        session.drain_observations = lambda: asyncio.sleep(0, result=NS(records=()))
        failed_unlink = Event()
        unlink = Path.unlink

        def interrupt_once(path, *args, **kwargs):
            if path == batch and not failed_unlink.is_set():
                failed_unlink.set()
                raise OSError("interrupted batch cleanup")
            return unlink(path, *args, **kwargs)

        with (
            self.assertLogs("minimal_vehicle.mapping", level="ERROR"),
            patch.object(Path, "unlink", interrupt_once),
        ):
            ticking = asyncio.create_task(mapping._flush_journal())
            try:
                await until(lambda: writer.sync_failed)
                self.assertTrue(batch.exists())
                self.assertFalse(failed_unlink.is_set())
                runtime.write_bytes(original)
                await until(failed_unlink.is_set)
                self.assertTrue(batch.exists())
                await until(lambda: not batch.exists() and not writer.sync_failed)
            finally:
                mapping._journal_stop.set()
                await ticking
        restored = self.storage.read_checkpoint(self.map_id)
        self.assertEqual(restored.checkpoint_id, key)
        self.assertEqual(restored.observation_context, writer.context)
        reopened = self.storage.open_journal(self.map_id, restored.observation_cut.watermark)
        self.assertEqual((reopened.committed_through, reopened.replay_batches()), (59, ()))
        self.assertEqual(mapping._save_not_before, deadline)

    def test_final_sdk_w15_tail_rejects_equal_length_runtime_from_w45(self):
        self.save_baseline()
        baseline = self.storage.read_checkpoint(self.map_id)
        final = self.fixture / "final-W15-tail"
        frozen = FixedCapture.read(final, journal=True)
        prefix = self.root / "incoming"
        for suffix in (".posegraph", ".data", ".journal-cut"):
            shutil.copyfile(final.with_suffix(suffix), prefix.with_suffix(suffix))
        runtime = prefix.with_suffix(".runtime")
        shutil.copyfile(self.fixture / "A-stable.runtime", runtime)
        self.assertEqual(runtime.stat().st_size, frozen.journal_cut.runtime.size)

        def install():
            return self.storage.save_fixed(
                self.map_id,
                frozen.raster,
                prefix,
                frozen.fixed,
                expected_checkpoint_id=baseline.checkpoint_id,
                expected_generation=1,
                observation_cut=self.log.synced_cut(59),
                observation_context=frozen.journal_cut.bind_record(self.batch.records[58]),
            )

        with self.assertRaisesRegex(ValueError, "runtime member"):
            install()
        self.assertEqual(self.storage.read_checkpoint(self.map_id), baseline)
        self.assertEqual(len(self.log.read_after()), 59)
        shutil.copyfile(final.with_suffix(".runtime"), runtime)
        install()
        committed = self.storage.read_checkpoint(self.map_id)
        self.assertEqual(committed.observation_cut.watermark, 59)
        self.assertEqual(committed.runtime, runtime.read_bytes())
        self.assertEqual(committed.fixed, frozen.fixed)
        self.assertEqual(len(self.log.read_after()), 59)

    async def test_empty_owner_bootstraps_all_durable_sources(self):
        mapping, session = self.mapping_with_peer()
        _, raster, writer = await mapping._start(self.map_id, False)
        self.assertIsNone(raster)
        self.assertFalse(session._forwarding)
        self.assertEqual((writer.committed_w, writer.next_source), (0, 60))
        self.assertEqual(self.ops, ["restore", "replay"])
        self.assertEqual(self.log.read_after()[0].sequence, 1)

    async def test_stale_result_or_unproven_position_preserves_official_group(self):
        self.save_baseline()
        before = self.storage.read_checkpoint(self.map_id)
        mapping, session = self.mapping_with_peer(stale=True)
        with self.assertRaises(SlamError):
            await mapping._start(self.map_id, True)
        self.assertTrue(session._closed)
        self.assertFalse(session._forwarding)
        self.assertFalse(self.pending_states)
        self.assertGreater(len(self.commands), 1)
        self.assertTrue(all(cmd == self.commands[0] for cmd in self.commands))

        mapping, session = self.mapping_with_peer()
        _, raster, _ = await mapping._start(self.map_id, True)
        self.assertFalse(session._forwarding)
        self.assertNotIn("start_live", self.ops)
        self.assertEqual(raster.grid_id, before.grid_id)
        self.assertIsNone(mapping.observation)
        self.assertEqual(self.storage.read_checkpoint(self.map_id), before)
        self.assertEqual(len(self.log.read_after()), 59)

    async def test_explicit_restore_rejection_and_changed_state_stop_before_replay(self):
        self.save_baseline()
        for fault, error in (
            ("rejected", "fixture rejection"),
            ("changed", "state changed"),
            ("query_failed", "state query failed"),
            ("drop_all", "authenticate native restore"),
        ):
            with self.subTest(fault=fault):
                self.ops.clear()
                mapping, session = self.mapping_with_peer(state_fault=fault)
                with self.assertRaisesRegex(SlamError, error):
                    await mapping._start(self.map_id, True)
                self.assertEqual(self.ops, ["restore"])
                if fault == "drop_all":
                    self.assertGreaterEqual(len(self.state_queries), 2)
                    self.assertEqual(len(self.commands), 1)
                else:
                    self.assertEqual(len(self.state_queries), 1)
                self.assertFalse(self.pending_states)
                self.assertFalse(session._forwarding)

    def test_runtime_requires_map_generation_and_byte_exact_terminal_metadata(self):
        cut = self.frozen.journal_cut
        for map_id, generation in (
            ("different", self.generation),
            (self.map_id, self.generation + 1),
        ):
            with self.assertRaises(ValueError):
                cut.check_map(map_id, generation)
        with self.assertRaisesRegex(ValueError, "different map content generation"):
            self.storage.save_fixed(
                self.map_id,
                self.frozen.raster,
                self.source,
                self.frozen.fixed,
                expected_checkpoint_id=None,
                expected_generation=1,
                observation_cut=replace(
                    self.log.synced_cut(cut.watermark), generation=self.generation + 1
                ),
                observation_context=cut.bind_record(self.batch.records[cut.watermark - 1]),
            )
        self.assertIsNone(self.storage.open().entries[self.map_id].checkpoint_id)
        data = json.loads(cut.receipt)
        context = bytes.fromhex(data["context_hex"]) + b" "
        data.update(context_hex=context.hex(), context_sha256=sha256(context).hexdigest())
        changed = replace(cut, receipt=json.dumps(data).encode())
        with self.assertRaisesRegex(ValueError, "original W metadata"):
            changed.bind_record(self.batch.records[cut.watermark - 1])


class MappingTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.scratch = tempfile.TemporaryDirectory()
        self.addCleanup(self.scratch.cleanup)
        self.root = Path(self.scratch.name)
        self.drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None)
        await self.open_mapping()
        self.addAsyncCleanup(self.close_mapping)

    async def open_mapping(self, *, native=False):
        self.slam = FixtureSlam()
        self.slam.native = native
        self.mapping = await Mapping.open(self.root, self.slam)
        self.start_worker()
        self.session = ControlSession("robot", 5, self.drive, mapping=self.mapping)

    def start_worker(self):
        self.preflight = []
        self.worker = asyncio.create_task(
            self.mapping.run(
                initial_matching_complete=lambda: self.preflight.append(self.mapping.localization)
            )
        )

    async def close_mapping(self):
        self.session.close()
        await self.mapping.close()
        await self.worker

    async def reply(self, raw):
        replies = self.session.receive(raw)
        if inspect.isawaitable(replies):
            replies = await replies
        if isinstance(replies, bytes):
            from senior_contracts.raster_binary import decode_batch

            self.packet = replies
            return decode_batch(replies, "robot").payload
        (result,) = replies
        return validate_frame(serialize_envelope(result), "robot").payload

    async def catalog(self):
        return (await self.reply(frame("map.catalog", 1))).data

    async def boot_with_bad_journal(self):
        await self.close_mapping()
        storage = MapStorage(self.root)
        storage.change("good", Receipt("seed-good", "create", 1), create=("good", "Good"))
        storage.change("bad", Receipt("seed-bad", "create", 2), create=("bad", "Bad"))
        journal = storage.open_journal("bad")
        journal.append(1, (b"invalid native observation",))
        await self.open_mapping(native=True)
        await asyncio.wait_for(self.mapping.initial_recovery_done.wait(), 1)
        return journal

    async def test_bad_startup_journal_leaves_catalog_and_switch_available(self):
        journal = await self.boot_with_bad_journal()
        navigation = Navigation(self.mapping, self.drive, NS())
        self.addAsyncCleanup(navigation.close)
        self.session.close()
        self.session = ControlSession(
            "robot", 5, self.drive, mapping=self.mapping, navigation=navigation
        )
        catalog = await self.catalog()
        self.assertEqual((catalog.phase, catalog.runtime_available), ("failed", True))
        self.assertEqual(catalog.selection.generation, 2)
        bad, good = catalog.selection.map_ref.model_dump(), catalog.entries[0].map_ref.model_dump()
        self.assertEqual(bad["map_id"], "bad")
        self.assertEqual(good["map_id"], "good")
        self.assertFalse(self.slam.starting.is_set())
        self.assertIsNone(self.slam.active)
        self.assertIsNone(self.mapping.observation)
        snapshot = self.session.snapshot().payload
        self.assertFalse(snapshot.localized)
        self.assertIsNone(snapshot.robot_pose)
        self.assertFalse(snapshot.navigation_ready)
        self.assertEqual(snapshot.navigation_block_reason, "current_map_localization_unavailable")

        authority = (await self.reply(frame("control.acquire", 2))).data.authority_id
        self.assertEqual(self.session.receive(intent(3, authority)), [])
        self.assertEqual(self.drive.velocity, Velocity(1, 0))

        stale = await self.reply(operation("map.activate", 4, "stale", 1, **good))
        self.assertEqual(stale.error.value, "conflict")
        retry = await self.reply(operation("map.activate", 5, "retry-bad", 2, **bad))
        self.assertEqual(retry.error.value, "unavailable")
        self.assertFalse(self.slam.starting.is_set())
        catalog = await self.catalog()
        self.assertEqual((catalog.phase, catalog.runtime_available), ("failed", True))
        self.assertTrue((await self.reply(operation("map.activate", 6, "switch", 2, **good))).ok)
        catalog = await self.catalog()
        self.assertEqual(catalog.selection.map_ref.map_id, "good")
        self.assertEqual((catalog.selection.generation, catalog.phase), (3, "mapping"))
        self.assertTrue(catalog.runtime_available)
        self.assertIsNone(self.mapping.localization_block_reason)
        self.assertEqual(self.session.snapshot().payload.vehicle_ui.mode, "manual")
        self.slam.active.emit(sample(21))
        await until(lambda: self.mapping.raster is not None)
        self.slam.active.observation = MappedObservation("good", self.slam.active.first_pose)
        snapshot = self.session.snapshot().payload
        self.assertTrue(snapshot.localized)
        self.assertTrue(snapshot.navigation_ready)
        self.assertEqual(journal.read_after()[0].payload, b"invalid native observation")

    async def test_bad_startup_journal_allows_explicit_delete(self):
        await self.boot_with_bad_journal()
        ref = (await self.catalog()).selection.map_ref.model_dump()
        self.assertTrue((await self.reply(operation("map.delete", 2, "delete", 2, **ref))).ok)
        catalog = await self.catalog()
        self.assertEqual([entry.map_ref.map_id for entry in catalog.entries], ["good"])
        self.assertIsNone(catalog.selection.map_ref)
        self.assertEqual((catalog.selection.generation, catalog.phase), (3, "idle"))
        self.assertTrue(catalog.runtime_available)

    async def test_bad_startup_journal_allows_explicit_clear(self):
        journal = await self.boot_with_bad_journal()
        ref = (await self.catalog()).selection.map_ref.model_dump()
        self.assertTrue((await self.reply(operation("map.clear", 2, "clear", 2, **ref))).ok)
        catalog = await self.catalog()
        self.assertEqual(catalog.selection.map_ref.model_dump(), ref)
        self.assertEqual((catalog.selection.generation, catalog.phase), (3, "mapping"))
        self.assertTrue(catalog.runtime_available)
        self.assertIsNotNone(self.slam.active)
        self.assertIsNone(self.mapping.localization_block_reason)
        self.assertEqual(journal.read_after()[0].payload, b"invalid native observation")

    async def test_bad_startup_journal_allows_explicit_create(self):
        await self.boot_with_bad_journal()
        self.assertTrue((await self.reply(operation("map.create", 2, "create", 2, name="New"))).ok)
        catalog = await self.catalog()
        self.assertEqual((catalog.selection.generation, catalog.phase), (3, "mapping"))
        self.assertTrue(catalog.runtime_available)
        self.assertEqual([entry.name for entry in catalog.entries], ["Good", "Bad", "New"])

    async def test_native_restore_rejection_keeps_management_across_retries(self):
        await self.close_mapping()
        storage = MapStorage(self.root)
        storage.change("good", Receipt("seed-good", "create", 1), create=("good", "Good"))
        storage.change("bad", Receipt("seed-bad", "create", 2), create=("bad", "Bad"))
        rejected = []

        async def resume(session, map_id, generation, *args):
            if map_id != "bad":
                return
            rejected.append(session)

            async def reply(*_):
                result = dict(
                    request_id=session._request_id,
                    success=False,
                    error="invalid cell support geometry",
                )
                return NS(success=True, message=json.dumps(dict(last_result=result)))

            session._io = NS(string_type=NS, trigger_type=NS(Request=NS))
            session._result_event = asyncio.Event()
            session._state = NS(service_is_ready=lambda: True)
            session._command = NS(
                get_subscription_count=lambda: 1, publish=lambda _: session._result_event.set()
            )
            session.service_timeout = 1
            session._service_reply = reply
            session._journal_command = SlamSession._journal_command.__get__(session)
            await SlamSession.resume_journal(session, map_id, generation, *args)

        with (
            patch.object(FixtureSession, "resume_journal", resume),
            self.assertLogs("minimal_vehicle.mapping", level="ERROR") as logs,
        ):
            await self.open_mapping(native=True)
            await asyncio.wait_for(self.mapping.initial_recovery_done.wait(), 1)
            self.assertIn(
                "SlamError: native restore rejected: invalid cell support geometry", logs.output[0]
            )
            selection = await self.failed_journal_catalog()
            bad = selection.map_ref.model_dump()
            good = (await self.catalog()).entries[0].map_ref.model_dump()
            retry = await self.reply(operation("map.activate", 2, "retry", 2, **bad))
            self.assertEqual(retry.error.value, "unavailable")
            self.assertEqual(await self.failed_journal_catalog(), selection)
            self.assertIsNone(self.slam.active)
            self.assertTrue((await self.reply(operation("map.activate", 3, "good", 2, **good))).ok)
            owner = self.slam.active
            retry = await self.reply(operation("map.activate", 4, "again", 3, **bad))
            self.assertEqual(retry.error.value, "unavailable")
            self.assertIs(self.slam.active, owner)
            self.assertTrue(owner.alive)
            self.assertEqual(len(rejected), 3)
            self.assertTrue(all(not session.alive for session in rejected))
            catalog = await self.catalog()
            self.assertEqual((catalog.phase, catalog.runtime_available), ("failed", True))
            self.assertEqual(catalog.selection.map_ref.model_dump(), good)
            self.assertTrue((await self.reply(operation("map.delete", 5, "delete", 3, **bad))).ok)
            self.assertTrue((await self.reply(operation("map.create", 6, "new", 3, name="New"))).ok)
            new = (await self.catalog()).selection.map_ref.model_dump()
            self.assertTrue((await self.reply(operation("map.clear", 7, "reset", 4, **new))).ok)
            catalog = await self.catalog()
            self.assertEqual((catalog.phase, catalog.selection.generation), ("mapping", 5))
            self.assertEqual([entry.name for entry in catalog.entries], ["Good", "New"])

    async def test_invalid_checkpoint_allows_explicit_clear_without_restore(self):
        await self.reply(operation("map.create", 1, "create", 0, name="A"))
        self.slam.active.emit(sample(21))
        await until(lambda: self.mapping.raster)
        await self.close_mapping()
        with patch.object(MapStorage, "read_checkpoint", side_effect=ValueError("bad checksum")):
            await self.open_mapping(native=True)
            await asyncio.wait_for(self.mapping.initial_recovery_done.wait(), 1)
            selection = await self.failed_journal_catalog()
            self.assertFalse(self.slam.starting.is_set())
            ref = selection.map_ref.model_dump()
            clear = operation("map.clear", 2, "reset", selection.generation, **ref)
            self.assertTrue((await self.reply(clear)).ok)
        catalog = await self.catalog()
        self.assertEqual((catalog.phase, catalog.runtime_available), ("mapping", True))
        self.assertEqual(catalog.selection.generation, selection.generation + 1)
        self.assertTrue(self.slam.active.alive)

    async def test_failed_native_candidate_cleanup_fences_later_starts(self):
        await self.reply(operation("map.create", 1, "create", 0, name="A"))
        await self.close_mapping()
        with (
            patch.object(FixtureSession, "resume_journal", side_effect=SlamError("rejected")),
            patch.object(FixtureSession, "close", side_effect=SlamError("cleanup failed")),
        ):
            await self.open_mapping(native=True)
            await asyncio.wait_for(self.mapping.initial_recovery_done.wait(), 1)
        self.assertIsNone(self.slam.active)
        catalog = await self.catalog()
        self.assertEqual((catalog.phase, catalog.runtime_available), ("failed", False))
        with patch.object(self.slam, "start") as start:
            result = await self.reply(operation("map.create", 2, "other", 1, name="B"))
            self.assertEqual(result.error.value, "unavailable")
            start.assert_not_called()

    async def test_runtime_start_failure_leaves_catalog_unavailable(self):
        await self.close_mapping()
        storage = MapStorage(self.root)
        storage.change("a", Receipt("seed", "create", 1), create=("a", "A"))
        with patch.object(FixtureSlam, "start", side_effect=SlamError("runtime failed to start")):
            await self.open_mapping(native=True)
            await asyncio.wait_for(self.mapping.initial_recovery_done.wait(), 1)
        catalog = await self.catalog()
        self.assertEqual((catalog.phase, catalog.runtime_available), ("failed", False))
        self.assertIsNone(self.slam.active)

    async def begin_restore(self, match):
        await self.reply(operation("map.create", 1, "new", 0, name="a"))
        selected = self.slam.active
        selected.emit(sample(21))
        await until(lambda: self.mapping.raster)
        await self.close_mapping()
        self.slam = FixtureSlam()
        self.slam.native = True
        self.mapping = await Mapping.open(self.root, self.slam)
        self.session = ControlSession("robot", 5, self.drive, mapping=self.mapping)
        old = FixtureSession(self.mapping._changed.set)
        old._recovering_pose = True
        old.suspend = lambda: None
        old.cell_owner = True
        old.observation = MappedObservation("old", old.first_pose)

        old.match = match
        from minimal_vehicle.mapping import JournalWriter

        start_fresh = self.mapping._start

        async def start(map_id, restoring):
            if not restoring:
                return await start_fresh(map_id, restoring)
            return old, occupancy_raster(sample(21)), JournalWriter(self.mapping.ref.map_id, old)

        self.mapping._start = start
        self.start_worker()

    async def test_restore_gate_waits_for_first_attempt_but_not_for_operator(self):
        gate = asyncio.Event()

        async def fail(attempt, seed, confirming):
            confirming()
            await gate.wait()
            return False

        await self.begin_restore(fail)
        await until(lambda: self.mapping.localization == "confirming")
        self.assertFalse(self.mapping.initial_recovery_done.is_set())
        self.assertFalse(self.preflight)
        self.assertIsNone(self.mapping.observation)
        self.assertEqual((await self.catalog()).selection.state, "matching")
        self.assertIsNotNone(self.session.snapshot().payload.map_grid_id)
        gate.set()
        await asyncio.wait_for(self.mapping.initial_recovery_done.wait(), 1)
        self.assertEqual(self.mapping.localization, "manual_required")
        self.assertEqual(self.preflight, ["manual_required"])

    async def test_switch_releases_preflight_once_despite_late_initial_match(self):
        cancelled = asyncio.Event()

        async def late(*_):
            try:
                await asyncio.Event().wait()
            except asyncio.CancelledError:
                cancelled.set()
                return True

        await self.begin_restore(late)
        await until(lambda: self.mapping.localization == "global_matching")
        self.assertFalse(self.preflight)
        result = await asyncio.wait_for(self.reply(operation("map.create", 2, "b", 1, name="b")), 1)
        self.assertTrue(result.ok)
        self.assertTrue(cancelled.is_set())
        self.assertEqual(self.preflight, ["ready"])
        self.assertIsNone(self.mapping.observation)

    async def test_close_during_initial_match_never_starts_preflight(self):
        async def wait(*_):
            await asyncio.Event().wait()

        await self.begin_restore(wait)
        await until(lambda: self.mapping.localization == "global_matching")
        await asyncio.wait_for(self.mapping.close(), 1)
        await asyncio.wait_for(self.worker, 1)
        self.assertFalse(self.preflight)
        self.assertFalse((await self.catalog()).runtime_available)

    async def test_backend_start_failure_keeps_management_unavailable(self):
        await self.reply(operation("map.create", 1, "create", 0, name="A"))
        await self.close_mapping()
        with patch.object(FixtureSlam, "start", side_effect=SlamError("backend unavailable")):
            await self.open_mapping(native=True)
            await asyncio.wait_for(self.mapping.initial_recovery_done.wait(), 1)
        catalog = await self.catalog()
        self.assertEqual((catalog.phase, catalog.runtime_available), ("failed", False))

    async def test_dead_owner_releases_preflight_as_unavailable(self):
        async def unavailable(*_):
            self.slam.active.alive = False
            return False

        await self.begin_restore(unavailable)
        await asyncio.wait_for(self.mapping.initial_recovery_done.wait(), 1)
        self.assertEqual(self.preflight, ["unavailable"])
        self.assertFalse((await self.catalog()).runtime_available)

    async def failed_journal_catalog(self):
        catalog = await self.catalog()
        self.assertEqual((catalog.phase, catalog.runtime_available), ("failed", True))
        self.assertEqual(self.mapping.localization, "unavailable")
        self.assertIsNone(self.mapping._match_task)
        self.assertIsNone(self.mapping.observation)
        snapshot = self.session.snapshot().payload
        self.assertFalse(snapshot.localized)
        self.assertIsNone(snapshot.robot_pose)
        self.assertFalse(snapshot.navigation_ready)
        self.assertEqual(snapshot.navigation_block_reason, "current_map_localization_unavailable")
        return catalog.selection

    async def poison_selected_owner(self):
        old = self.slam.active
        old.emit(sample(20))
        await until(lambda: self.mapping.raster)
        old.observation = MappedObservation("bad", old.first_pose)
        old.suspend = lambda: None
        old._io = self.slam
        old._attempt = ""
        old._recovering_pose = False
        old._changed = old.wake
        old.journal_owner = None
        old.localization_lost = self.mapping._lost
        old._lose = SlamSession._lose.__get__(old)
        SlamSession._journal_status(old, "owner", True)
        return await self.failed_journal_catalog()

    async def test_poisoned_owner_isolated_until_explicit_clear(self):
        await self.reply(operation("map.create", 1, "create", 0, name="A"))
        old = self.slam.active
        selection = await self.poison_selected_owner()
        ref = selection.map_ref.model_dump()
        clear = operation("map.clear", 2, "reset", selection.generation, **ref)
        self.assertTrue((await self.reply(clear)).ok)
        self.assertIsNot(self.slam.active, old)
        self.assertFalse(self.slam.active.journal_poisoned)
        self.assertEqual((await self.catalog()).phase, "mapping")

    async def test_poisoned_owner_allows_switch_to_healthy_map(self):
        await self.reply(operation("map.create", 1, "good", 0, name="Good"))
        good = (await self.catalog()).selection.map_ref
        await self.reply(operation("map.create", 2, "bad", 1, name="Bad"))
        old = self.slam.active
        selection = await self.poison_selected_owner()
        switch = operation("map.activate", 3, "switch", selection.generation, **good.model_dump())
        self.assertTrue((await self.reply(switch)).ok)
        self.assertFalse(old.alive)
        catalog = await self.catalog()
        self.assertEqual(catalog.selection.map_ref, good)
        self.assertEqual((catalog.phase, catalog.runtime_available), ("mapping", True))
        self.assertIsNone(self.mapping.localization_block_reason)

    async def test_old_failed_tail_reopens_for_explicit_clear(self):
        await self.reply(operation("map.create", 1, "create", 0, name="A"))
        map_id = self.mapping.ref.map_id
        await self.close_mapping()
        log = MapStorage(self.root).open_journal(map_id)
        owner = "00000000-0000-4000-8000-000000000001"

        def record(sequence, status):
            meta = json.dumps(
                dict(
                    owner_id=owner,
                    map_id=map_id,
                    content_generation=log.synced_cut().generation,
                    evidence_epoch_id=owner,
                    reference_generation="reference",
                    legacy=False,
                    fixed_status=status,
                    error="",
                    graph_before=1,
                    graph_after=1,
                    continuation={},
                    algorithm_version=1,
                    laser_frame="mv_circle_end_projection",
                    projection_bins=900,
                    installation_hex="00",
                    circle=sequence,
                    prediction_version=1,
                    source_stamp_ns=sequence,
                    source="laser",
                    prediction_source="odom",
                    sensor_frame="laser",
                    body_frame="base",
                )
            ).encode()
            body = RECORD_HEADER.pack(b"MVOBSRC\0", 3, sequence, len(meta), 1, 1, 1) + meta + b"abc"
            return body + sha256(body).digest()

        records = (record(1, 0), record(2, 3))
        log.append(1, records)
        commands = []

        async def command(session, op, fields):
            commands.append(op)
            return dict(
                version=1,
                mode="replay",
                cell_owner=True,
                poisoned=False,
                map_id=map_id,
                content_generation=fields["content_generation"],
                owner_id=owner,
                assigned=0,
                completed=0,
                acked=0,
            )

        # Exercise the real journal decoder and restore checks with a transport stub.
        with (
            patch.object(FixtureSession, "resume_journal", SlamSession.resume_journal),
            patch.object(FixtureSession, "_journal_command", command, create=True),
        ):
            await self.open_mapping(native=True)
            await asyncio.wait_for(self.mapping.initial_recovery_done.wait(), 1)
        self.assertEqual(commands, ["restore"])
        self.assertIsNone(self.slam.active)
        selection = await self.failed_journal_catalog()
        ref = selection.map_ref.model_dump()
        clear = operation("map.clear", 2, "reset", selection.generation, **ref)
        self.assertTrue((await self.reply(clear)).ok)
        catalog = await self.catalog()
        self.assertEqual((catalog.phase, catalog.runtime_available), ("mapping", True))
        self.assertEqual(catalog.selection.generation, selection.generation + 1)
        self.assertIsNone(self.mapping.localization_block_reason)
        self.assertEqual(tuple(r.payload for r in log.read_after()), records)
        self.assertEqual(self.mapping._journal.log.committed_through, 0)

    async def test_matching_manual_retry_and_late_result_after_switch(self):
        await asyncio.wait_for(self.mapping.initial_recovery_done.wait(), 1)
        self.assertIsNone(self.mapping.ref)
        self.assertEqual(self.preflight, ["ready"])
        await self.reply(operation("map.create", 1, "create", 0, name="A"))
        old = self.slam.active
        old.emit(sample(20))
        await until(lambda: self.mapping.raster)
        old.observation = MappedObservation("old", old.first_pose)
        home = self.mapping.home
        attempts = []
        finished = asyncio.Event()

        async def match(attempt, seed, confirming):
            attempts.append((attempt, seed))
            if seed is None:
                return False
            confirming()
            try:
                await finished.wait()
            except asyncio.CancelledError:
                pass
            return True

        old.match = match
        old.suspend = lambda: None
        self.mapping._lost(old)
        self.assertIsNone(self.mapping.observation)
        await until(lambda: self.mapping.localization == "manual_required")
        snap = self.session.snapshot().payload
        self.assertFalse(snap.localized)
        self.assertEqual(snap.navigation_block_reason, "localization_pending_calibration")
        self.assertEqual((await self.catalog()).selection.state, "pending_calibration")
        ref = self.mapping.ref.model_dump()
        hint = operation("map.calibrate", 2, "seed", 1, **ref, x=0.1, y=0.05, yaw=2)
        self.assertTrue((await self.reply(hint)).ok)
        self.assertTrue((await self.reply(hint)).ok)
        await until(lambda: len(attempts) == 2)
        self.assertNotEqual(attempts[0][0], attempts[1][0])
        self.assertEqual(self.mapping.home, home)
        snap = self.session.snapshot().payload
        self.assertIsNone(snap.robot_pose)
        self.assertEqual(snap.navigation_block_reason, "localization_matching")
        self.assertTrue((await self.reply(operation("map.create", 3, "switch", 1, name="B"))).ok)
        finished.set()
        await asyncio.sleep(0)
        self.assertIsNone(self.mapping.observation)
        self.assertNotEqual(self.mapping.ref.map_id, ref["map_id"])
        stale = operation("map.calibrate", 4, "late", 1, **ref, x=0.1, y=0.05, yaw=2)
        self.assertEqual((await self.reply(stale)).error, "conflict")
        self.assertEqual(self.preflight, ["ready"])

    async def test_home_wire_edit_before_first_pose_retry_restart_and_conflicts(self):
        self.assertTrue((await self.reply(operation("map.create", 1, "new", 0, name="A"))).ok)
        ref = self.mapping.ref.model_dump()
        request = operation(
            "map.home", 2, "home", 1, **ref, expected_home_revision=0, x=2, y=3, yaw=0.4
        )
        self.assertTrue((await self.reply(request)).ok)
        self.assertTrue((await self.reply(request)).ok)
        self.assertEqual(self.mapping.home, (RobotPosePayload(x=2, y=3, yaw=0.4), 1))
        self.slam.active.emit(sample(11))
        await until(lambda: self.mapping.raster is not None)
        snap = self.session.snapshot().payload
        self.assertEqual(snap.home_revision, 1)
        self.assertEqual(snap.home.map_ref, self.mapping.ref)
        self.assertEqual(
            (
                await self.reply(
                    operation(
                        "map.home", 3, "home", 1, **ref, expected_home_revision=1, x=4, y=5, yaw=0
                    )
                )
            ).error,
            "conflict",
        )
        self.assertEqual(
            (
                await self.reply(
                    operation(
                        "map.home", 4, "stale", 1, **ref, expected_home_revision=0, x=4, y=5, yaw=0
                    )
                )
            ).error,
            "conflict",
        )
        self.assertEqual(
            (
                await self.reply(frame("operation.query", 5, {"operation_id": "home", "body": {}}))
            ).status,
            "succeeded",
        )
        await self.close_mapping()
        await self.open_mapping()
        self.assertTrue((await self.reply(request)).ok)
        self.assertEqual(self.mapping.home[1], 1)

    async def test_first_checkpoint_waits_for_first_pose_and_keeps_it(self):
        await self.reply(operation("map.create", 1, "new", 0, name="A"))
        session = self.slam.active
        session.first_pose = None
        session.emit(sample(11))
        await self.mapping._save_latest()
        self.assertIsNone(self.mapping._catalog.entries[self.mapping.ref.map_id].checkpoint_id)
        p = RobotPosePayload(x=1, y=2, yaw=0.3)
        session.first_pose = p
        session.observation = MappedObservation("a" * 64, RobotPosePayload(x=8, y=9, yaw=0))
        session.wake()
        await until(lambda: self.mapping.home[0] is not None)
        self.assertEqual(self.mapping.home, (p, 1))
        session.emit(sample(12))
        await self.mapping._save_latest()
        self.assertEqual(self.mapping.home, (p, 1))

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

    async def native_journal_fixture(self):
        await self.close_mapping()
        await self.open_mapping(native=True)
        fixture = Path(os.environ["MV_NATIVE_RUNTIME_FIXTURE"])
        original = json.loads((fixture / "durable-batches.json").read_bytes())[0]
        whole = SealedObservations.decode(json.dumps(original))
        map_id, generation = whole.content_identity
        with patch("minimal_vehicle.mapping.uuid4", return_value=NS(hex=map_id)):
            await self.reply(operation("map.create", 1, "journal-map", 0, name="Journal"))
        with self.mapping._storage.database.connect(write=True) as db:
            db.execute("UPDATE maps SET generation=? WHERE id=?", (generation, map_id))
        session = self.slam.active
        session.cell_owner = True
        session.journal_poisoned = False
        session.require_clean_journal = SlamSession.require_clean_journal.__get__(session)
        session.service_timeout = 2
        session.journal_owner = whole.owner
        # Re-seal the same real native sources at the capture W45 to exercise separate drain calls.
        batches = []
        for start, end in ((1, 45), (46, 59)):
            items = original["records"][start - 1 : end]
            digest = sha256()
            for i, payload in enumerate(whole.records[start - 1 : end], start):
                digest.update(pack("<QI", i, len(payload)) + payload)
            batches.append(
                SealedObservations.decode(
                    json.dumps(
                        dict(
                            original,
                            records=items,
                            first_sequence=start,
                            last_sequence=end,
                            batch_sha256=digest.hexdigest(),
                        )
                    )
                )
            )
        writer = self.mapping._journal
        writer.log = self.mapping._storage.open_journal(writer.map_id)
        return session, fixture, batches, writer

    async def native_capture(self, prefix, source):
        for suffix in (
            ".fixed",
            ".fixed-grid",
            ".fixed-proof",
            ".journal-cut",
            ".runtime",
            ".posegraph",
            ".data",
        ):
            shutil.copyfile(source.with_suffix(suffix), prefix.with_suffix(suffix))
        return await asyncio.to_thread(FixedCapture.read, prefix, journal=True)

    @contextmanager
    def stalled_checkpoint_update(self):
        entered, release = Event(), Event()
        storage = self.mapping._storage
        connect = storage._connect

        def stall():
            entered.set()
            if not release.wait(5):
                raise RuntimeError("SQLite update fixture timed out")
            return 0

        @contextmanager
        def traced(*, write=False):
            with connect(write=write) as db:
                db.create_function("stall_cut", 0, stall)
                yield db

        with storage._connect(write=True) as db:
            db.execute("""CREATE TRIGGER stall_cut BEFORE UPDATE OF checkpoint_key ON maps
                          BEGIN SELECT stall_cut(); END""")
        with patch.object(storage, "_connect", traced):
            try:
                yield entered, release
            finally:
                release.set()

    @unittest.skipUnless(os.getenv("MV_NATIVE_RUNTIME_FIXTURE"), "requires native ledger capture")
    async def test_incremental_sync_continues_during_stalled_sql_commit(self):
        session, fixture, batches, writer = await self.native_journal_fixture()
        source = fixture / "A-stable"
        exported = batches[0]

        async def drain():
            return exported

        session.checkpoint = lambda prefix: self.native_capture(prefix, source)
        session.drain_observations = drain
        session.acknowledge_observations = lambda _: None
        with self.stalled_checkpoint_update() as (entered, release):
            session.fixed_hint = FixedCapture.read(source).fixed.identity
            session.wake()
            try:
                await until(entered.is_set)
                exported = batches[1]
                await until(lambda: writer.log.committed_through == 59)
                self.assertEqual(writer.committed_w, 0)
                with self.assertRaisesRegex(OSError, "missing SLAM checkpoint"):
                    self.mapping._storage.read_checkpoint(writer.map_id)
            finally:
                release.set()
            await until(lambda: writer.committed_w == 45 and not writer.awaiting_verification)
        saved = self.mapping._storage.read_checkpoint(writer.map_id)
        self.assertEqual(saved.observation_cut.watermark, 45)
        self.assertEqual([r.sequence for r in writer.log.read_after(45)], list(range(46, 60)))

    @unittest.skipUnless(os.getenv("MV_NATIVE_RUNTIME_FIXTURE"), "requires native ledger capture")
    async def test_unlink_failure_keeps_the_next_full_save_deadline(self):
        session, fixture, batches, writer = await self.native_journal_fixture()
        source = fixture / "A-stable"
        captures = []

        async def capture(prefix):
            captures.append(source.name)
            return await self.native_capture(prefix, source)

        session.checkpoint = capture
        session.acknowledge_observations = lambda _: None
        for batch in batches:
            session.drain_observations = lambda batch=batch: asyncio.sleep(0, result=batch)
            await self.mapping._drain_batch(writer)
        session.drain_observations = lambda: asyncio.sleep(0, result=NS(records=()))
        unlink = Path.unlink
        blocked = True

        def deny_collection(path, *args, **kwargs):
            if blocked and path.parent == writer.log.directory and path.suffix == ".batch":
                raise OSError("batch still in use")
            return unlink(path, *args, **kwargs)

        loop = asyncio.get_running_loop()
        clock = loop.time
        with (
            self.assertLogs("minimal_vehicle.mapping", level="ERROR"),
            patch.object(Path, "unlink", deny_collection),
        ):
            session.fixed_hint = FixedCapture.read(source).fixed.identity
            session.wake()
            await until(lambda: self.mapping._save_timer is not None)
            self.assertEqual(writer.committed_w, 45)
            self.assertAlmostEqual(self.mapping._save_not_before - clock(), 30, delta=2)
            source = fixture / "final-W15-tail"
            with (
                patch.object(loop, "slow_callback_duration", float("inf")),
                patch.object(loop, "time", lambda: clock() + 31),
            ):
                await until(lambda: writer.committed_w == 59)
                await until(lambda: not self.mapping._lock.locked())
                self.assertEqual(len(list(writer.log.directory.glob("*.batch"))), 2)
                blocked = False
                await until(lambda: not list(writer.log.directory.glob("*.batch")))
        self.assertEqual(captures, ["A-stable", "final-W15-tail"])
        self.assertEqual(
            self.mapping._storage.read_checkpoint(writer.map_id).observation_cut.watermark, 59
        )

    @unittest.skipUnless(os.getenv("MV_NATIVE_RUNTIME_FIXTURE"), "requires native ledger capture")
    async def test_sealed_journal_retry_and_sqlite_rollback(self):
        session, fixture, batches, writer = await self.native_journal_fixture()
        acked = []
        exported = batches[0]

        async def drain():
            return exported

        session.drain_observations = drain
        session.acknowledge_observations = acked.append
        # Failed directory sync must not ACK even if the exclusive file link exists.
        with patch(
            "minimal_vehicle.observation_journal.sync_directory", side_effect=OSError("sync")
        ):
            with self.assertRaises(OSError):
                await self.mapping._drain_batch(writer)
        self.assertEqual(acked, [])
        for _ in range(2):
            await self.mapping._drain_batch(writer)
        self.assertEqual(acked, [45, 45])
        self.assertEqual([r.sequence for r in writer.log.read_after()], list(range(1, 46)))

        # After authenticated readback a repeated sealed batch must still be acknowledged.
        requested = []
        source = fixture / "A-stable"

        async def capture(prefix):
            requested.append(source.name)
            return await self.native_capture(prefix, source)

        session.checkpoint = capture
        session.fixed_hint = FixedCapture.read(source).fixed.identity
        session.wake()
        await until(lambda: writer.committed_w == 45 and not writer.awaiting_verification)
        first = self.mapping._storage.read_checkpoint(writer.map_id)
        self.assertEqual(first.observation_cut.watermark, 45)
        self.assertTrue(first.observation_context.endswith(batches[0].records[-1]))
        await self.mapping._drain_batch(writer)
        self.assertEqual(acked[-1], 45)
        self.assertEqual(list(writer.log.directory.glob("*.batch")), [])
        self.assertEqual(
            self.mapping._storage.open_journal(writer.map_id, 45).committed_through, 45
        )

        # Without another persistent hint, the newer durable batch schedules W59.
        exported = batches[1]
        await until(lambda: writer.log.committed_through == 59)
        source = fixture / "final-W15-tail"
        clock = asyncio.get_running_loop()
        real_time = clock.time
        offset = 31
        with sqlite3.connect(self.root / "vehicle.db") as db:
            db.execute("""CREATE TRIGGER reject_journal BEFORE UPDATE OF checkpoint_key ON maps
                          BEGIN SELECT RAISE(ABORT, 'failed journal cut install'); END""")
        with (
            patch.object(clock, "slow_callback_duration", float("inf")),
            patch.object(clock, "time", lambda: real_time() + offset),
        ):
            with self.assertLogs("minimal_vehicle.mapping", level="ERROR"):
                await until(lambda: self.mapping.catalog("robot").phase == "failed")
            self.assertEqual(self.mapping._storage.read_checkpoint(writer.map_id), first)
            self.assertEqual([r.sequence for r in writer.log.read_after(45)], list(range(46, 60)))
            with sqlite3.connect(self.root / "vehicle.db") as db:
                db.execute("DROP TRIGGER reject_journal")
            offset += 2
            await until(lambda: writer.committed_w == 59 and not writer.awaiting_verification)
        self.assertEqual(requested, ["A-stable", "final-W15-tail", "final-W15-tail"])
        second = self.mapping._storage.read_checkpoint(writer.map_id)
        self.assertEqual(second.observation_cut.watermark, 59)
        self.assertEqual(first.grid_id, second.grid_id)
        self.assertEqual(writer.log.read_after(59), ())
        self.assertTrue(second.observation_context.endswith(batches[1].records[-1]))
        self.assertEqual(self.mapping._storage.read_checkpoint(writer.map_id), second)
        # A superseded seal cannot claim the latest batch's idempotent ACK.
        exported = batches[0]
        previous_acks = list(acked)
        with self.assertRaises(JournalConflict):
            await self.mapping._drain_batch(writer)
        self.assertEqual(acked, previous_acks)

        entered, release = asyncio.Event(), asyncio.Event()

        async def delayed():
            entered.set()
            await release.wait()
            return batches[1]

        async def old_drain():
            async with self.mapping._journal_lock:
                await self.mapping._drain_batch(writer)

        session.drain_observations = delayed
        previous_acks = list(acked)
        draining = asyncio.create_task(old_drain())
        await asyncio.wait_for(entered.wait(), 2)
        ref = self.mapping.ref.model_dump()
        clear = asyncio.create_task(
            self.reply(operation("map.clear", 2, "journal-clear", 1, **ref))
        )
        try:
            await until(lambda: self.mapping._journal is not writer)
        finally:
            release.set()
        await draining
        self.assertTrue((await clear).ok)
        self.assertEqual(acked, previous_acks)
        clean = self.mapping._storage.open_journal(writer.map_id)
        self.assertEqual(
            (clean.synced_cut().generation, clean.committed_through),
            (batches[0].content_identity[1] + 1, 0),
        )

    @unittest.skipUnless(os.getenv("MV_NATIVE_RUNTIME_FIXTURE"), "requires native ledger capture")
    async def test_frozen_cut_inside_batch_and_poison_during_real_sql_update(self):
        session, fixture, batches, writer = await self.native_journal_fixture()
        # Re-seal the actual unmodified native records as one legal export.
        payloads = batches[0].records + batches[1].records
        digest = sha256()
        for seq, record in enumerate(payloads, 1):
            digest.update(pack("<QI", seq, len(record)) + record)
        batch = SealedObservations.decode(
            json.dumps(
                dict(
                    version=1,
                    owner_id=batches[0].owner,
                    first_sequence=1,
                    last_sequence=59,
                    batch_sha256=digest.hexdigest(),
                    records=[
                        dict(sequence=i, payload_hex=record.hex())
                        for i, record in enumerate(payloads, 1)
                    ],
                )
            )
        )
        source = fixture / "A-stable"
        observations = []

        async def capture(prefix):
            observations.append(("capture", writer.log.committed_through))
            return await self.native_capture(prefix, source)

        async def drain():
            observations.append(("drain", writer.log.committed_through))
            return batch

        session.checkpoint = capture
        session.drain_observations = drain
        session.acknowledge_observations = lambda seq: observations.append(("ack", seq))
        session.fixed_hint = FixedCapture.read(source).fixed.identity
        session.wake()
        await until(lambda: writer.committed_w == 45 and not writer.awaiting_verification)
        first = self.mapping._storage.read_checkpoint(writer.map_id)
        self.assertEqual(observations[:3], [("capture", 0), ("drain", 0), ("ack", 59)])
        self.assertEqual((first.observation_cut.watermark, writer.log.committed_through), (45, 59))
        self.assertEqual([r.payload for r in writer.log.read_after(45)], list(payloads[45:]))
        self.assertEqual(len(list(writer.log.directory.glob("*.batch"))), 1)

        storage = self.mapping._storage
        source = fixture / "final-W15-tail"
        loop = asyncio.get_running_loop()
        now = loop.time
        with (
            self.stalled_checkpoint_update() as (entered, release),
            patch.object(loop, "slow_callback_duration", float("inf")),
            patch.object(loop, "time", lambda: now() + 31),
        ):
            with self.assertLogs("minimal_vehicle.mapping", level="ERROR"):
                try:
                    await until(entered.is_set)
                    self.assertEqual(storage.read_checkpoint(writer.map_id), first)
                    session.journal_poisoned = True
                    session.wake()
                finally:
                    release.set()
                await until(lambda: self.mapping.catalog("robot").phase == "failed")
        self.assertEqual(storage.read_checkpoint(writer.map_id), first)
        self.assertEqual([r.sequence for r in writer.log.read_after(45)], list(range(46, 60)))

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
        pinned = (await self.reply(json.dumps(raw))).data.raster_batch.read_id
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
        catalog = await self.catalog()
        self.assertEqual((catalog.phase, catalog.runtime_available), ("failed", False))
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
            self.assertFalse((await self.catalog()).runtime_available)
            old.emit(sample(99))
            await asyncio.sleep(0.03)
            self.assertIsNone(self.mapping.raster)
            self.assertFalse(
                (await self.reply(operation("map.create", 4, "other", 2, name="B"))).ok
            )
            start.assert_not_called()
            self.assertFalse((await self.catalog()).runtime_available)
            self.assertEqual((await self.mapping.query("clear"))[0], "failed")

    async def test_create_switch_stale_callback_replay_and_delete(self):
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
        pinned = (await self.reply(json.dumps(read))).data.raster_batch.read_id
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
        durable = cell_raster(CellDisplay(1, 1, Geometry(1, 1, 0.03, 0, 0, 0), bytes(1)))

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
                + pack(
                    "<ddd4q4Q3I",
                    0.03,
                    0,
                    0,
                    0,
                    0,
                    1,
                    1,
                    revision,
                    revision,
                    0,
                    0xAF63BD4C8601B7DF,
                    0,
                    0,
                    0,
                )
            )
            payload = pack("<8sIQQ", b"MVFIXED\0", 3, 28 + len(body), 1) + body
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
            return FixedCapture(fixed, durable)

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
            pinned = manifest.raster_batch.read_id
            self.assertEqual(self.packet[-1], 67)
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
        self.assertEqual(saved.grid_id, durable.grid_id)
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

    def test_first_home_pose_requires_matching_odom_and_retains_first_slam_pose(self):
        rotation = NS(x=0, y=0, z=0, w=1)
        base = NS(translation=NS(x=0, y=0), rotation=rotation)
        session = SlamSession.__new__(SlamSession)
        session.first_pose = None
        session.observation = None
        session._source_id = "source"
        session._changed = lambda: None
        session._io = NS(
            loop=NS(call_soon_threadsafe=lambda callback: callback()),
            config=NS(base_frame="base"),
            odom_transform=lambda *_: None,
        )
        message = NS(
            header=NS(stamp=1),
            pose=NS(
                pose=NS(
                    position=NS(x=1, y=2),
                    orientation=rotation,
                )
            ),
        )
        session._sdk_pose = message
        session._update_anchor()
        self.assertIsNone(session.first_pose)
        session._io.odom_transform = lambda *_: base
        session._update_anchor()
        self.assertEqual(session.first_pose, RobotPosePayload(x=1, y=2, yaw=0))
        message.pose.pose.position.x = 9
        session._sdk_pose = message
        session._update_anchor()
        self.assertEqual(session.first_pose, RobotPosePayload(x=1, y=2, yaw=0))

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
        self.assertEqual(session.observation.scan.points[0], 3.25)
        local_frame, local_points = SlamIO.project_local_scan(io, "laser", np.array([[1.0, 0.0]]))
        self.assertEqual(local_frame, "base")
        self.assertEqual(local_points[0, 0], 1.25)

        base.translation.x = 4
        with patch("minimal_vehicle.slam_io.monotonic", return_value=20.49):
            session.update_observation()
        self.assertEqual(session.observation.pose.x, 4)
        self.assertEqual(session.observation.scan.points[0], 5.25)
        self.assertEqual(session.observation.scan.expires_at, 20.5)

        # Compensated endpoints already include the physical laser offset.
        scan.header.frame_id = "body"
        session._scan = ReceivedScan(2, 20.0, scan, compensated=True)
        io.odom_transform = lambda *_: None
        with patch("minimal_vehicle.slam_io.monotonic", return_value=20.49):
            session.update_observation()
            self.assertIsNone(session.observation.scan)

            def at_stamp(frame, stamp):
                self.assertEqual(frame, "body")
                self.assertIs(stamp, scan.header.stamp)
                return NS(translation=NS(x=2, y=0), rotation=rotation)

            io.odom_transform = at_stamp
            session.update_observation()
            self.assertEqual(session.observation.pose.x, 4)
            self.assertEqual(session.observation.scan.points[0], 3)
            projected = session.observation.scan
            session.update_observation()
            self.assertIs(session.observation.scan, projected)
            session._map_from_odom = RobotPosePayload(x=1, y=0, yaw=0)
            session.update_observation()
            self.assertEqual(session.observation.scan.points[0], 4)
            self.assertEqual(session.observation.scan.expires_at, 20.5)
            corrected = session.observation.scan
            session._scan = ReceivedScan(3, 20.48, scan, compensated=True)
            io.odom_transform = lambda *_: None
            session.update_observation()
            self.assertIs(session.observation.scan, corrected)

        with patch("minimal_vehicle.slam_io.monotonic", return_value=20.5):
            session.update_observation()
        self.assertEqual(session.observation.pose.x, 5)
        self.assertIsNone(session.observation.scan)
        with patch("minimal_vehicle.slam_io.monotonic", return_value=20.51):
            io.odom_transform = at_stamp
            session.update_observation()
            self.assertEqual(session.observation.scan.sequence, 3)
            io.odom_transform = lambda *_: None
            session._map_from_odom = origin
            session.update_observation()
            self.assertIsNone(session.observation.scan)

            io.odom_transform = at_stamp
            session.update_observation()
            self.assertEqual(session.observation.scan.sequence, 3)
            io.odom_transform = lambda *_: None
            scan.ranges = [float("inf")]
            session._scan = ReceivedScan(4, 20.51, scan, compensated=True)
            session.update_observation()
            self.assertIsNone(session.observation.scan)

    async def test_snapshot_reuses_fixed_map_scan_deadline_until_switch(self):
        self.assertTrue((await self.reply(operation("map.create", 1, "first", 0, name="First"))).ok)
        previous = self.slam.active
        previous.emit(sample(34))
        await until(lambda: self.mapping.raster is not None)
        previous.observation = MappedObservation(
            "1" * 64,
            RobotPosePayload(x=1.0, y=2.0, yaw=1.0),
            MappedScan(7, 10.0, 1, [3.0, 4.0]),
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
                self.assertEqual(report["local_observations"]["lidar"]["points"], [1, 0])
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
            if isinstance(message, bytes):
                from senior_contracts.raster_binary import decode_batch

                self.packet = message
                payload = decode_batch(message, "robot").model_dump(mode="json")
            else:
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
        previews = node.create_publisher(LaserScan, "/lidar/body_scan", qos_profile_sensor_data)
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
                # The stock SDK consumes only the projection. Its first hit is
                # already at (0.25, 1.7) in body coordinates before odometry.
                body = LaserScan()
                body.header.stamp, body.header.frame_id = stamp, "fixture_base"
                body.angle_min = math.atan2(1.7, 0.25)
                body.angle_increment = scan.angle_increment
                body.angle_max = body.angle_min + 179 * body.angle_increment
                body.range_min, body.range_max = scan.range_min, scan.range_max
                body.ranges = [math.hypot(0.25, r) for r in scan.ranges]
                previews.publish(body)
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
                        request = json.loads(
                            frame("map.manifest", 4, {"map_ref": ref, "raster_read": {}})
                        )
                        request["raster_owner"] = {
                            "epoch": request["connection_epoch"],
                            "controller_generation": 1,
                            "sequence": 1,
                            "active_controllers": [1],
                        }
                        await peer.send(json.dumps(request))
                        batch = (await peer.receive("response"))["payload"]["data"]
                        self.assertEqual(batch["raster_batch"]["offset"], 0)
                        self.assertLessEqual(len(peer.packet), 65536)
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
                            self.assertAlmostEqual(payload["scan_points"][0], -1.7, places=5)
                            self.assertAlmostEqual(payload["scan_points"][1], 0.25, places=5)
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
