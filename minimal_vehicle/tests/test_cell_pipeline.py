"""Private classified display and real native v3 cut -> existing paired storage."""

import asyncio
import json
import os
import sqlite3
import tempfile
import unittest
from hashlib import sha256
from pathlib import Path
from struct import pack
from types import SimpleNamespace as NS

from senior_contracts.mapping import MapRefPayload

from minimal_vehicle.map_storage import MapStorage, Receipt, graph_files
from minimal_vehicle.mapping import Mapping
from minimal_vehicle.raster import Raster, cell_raster, decode_cell_display
from minimal_vehicle.slam_io import SlamError, SlamSession
from minimal_vehicle.stable_checkpoint import FixedCapture


def display_packet(cells, *, revision=1, resolution=0.03):
    return pack(
        "<8sIQQIIdddd", b"MVCELLS\0", 1, 7, revision, len(cells), 1, resolution, 0.0, 0.0, 0.0
    ) + bytes(cells)


class CellDisplayTests(unittest.TestCase):
    def test_candidate_only_change_has_distinct_typed_tile_identity(self):
        before = cell_raster(decode_cell_display(display_packet([0, 1, 2, 0, 4])))
        after = cell_raster(
            decode_cell_display(display_packet([0, 1, 2, 3, 4], revision=2)), before
        )
        self.assertNotEqual(before.grid_id, after.grid_id)
        self.assertEqual(after.tiles, (bytes([0, 1, 2, 3, 4]),))
        manifest = after.manifest("robot", MapRefPayload(map_id="map", reference_revision=0))
        self.assertEqual(manifest.raster_version, 2)
        # Identical numeric bytes may mean probabilities to the historical reader.
        occupancy = Raster.build(after.geometry, bytes([0, 1, 2, 3, 4]))
        self.assertNotEqual(occupancy.grid_id, after.grid_id)

    def test_private_envelope_rejects_wrong_version_scale_and_cells(self):
        for payload in (
            display_packet([0, 5]),
            display_packet([0], resolution=0.05),
            display_packet([0])[:-1],
            b"bad-magic" + display_packet([0])[9:],
        ):
            with self.subTest(payload=payload[:16]), self.assertRaises(ValueError):
                decode_cell_display(payload)


class NativeCellSessionTests(unittest.IsolatedAsyncioTestCase):
    def session(self, mode):
        session = SlamSession.__new__(SlamSession)
        session._closed = False
        session._process = NS(returncode=None)
        session.cell_owner = mode
        session.latest = NS(data="stock pixels")
        session.stable_grid = None
        session.display_changed = None
        session.fixed_hint = None
        session.restored_fixed = None
        session._forwarding = True
        session.pending_serialization = None
        session._io = NS(
            native=True,
            loop=asyncio.get_running_loop(),
            config=NS(service_timeout=0.1),
            pause_type=NS(Request=lambda: NS()),
            serialize_type=NS(Request=lambda **kw: NS(**kw)),
        )
        session._pause, session._serialize = object(), object()
        session._map_seen = asyncio.Event()
        session.wakes = []
        session._changed = lambda: session.wakes.append(True)
        return session

    async def test_unidentified_fresh_owner_ignores_stock_save_signal(self):
        session = self.session(None)
        session._store_grid(session.latest)
        self.assertEqual(session.wakes, [])
        session._store_owner(True)
        session._store_grid(session.latest)
        self.assertEqual(session.wakes, [])
        display = decode_cell_display(display_packet([0, 1, 2, 3, 4], revision=4))
        session._store_cells(display)
        session._store_cells(decode_cell_display(display_packet([0, 1, 2, 0, 4], revision=3)))
        self.assertIs(session.stable_grid, display)
        self.assertEqual(session.wakes, [])

    async def test_missing_cell_receipt_fails_without_stock_two_map_wait(self):
        session = self.session(True)
        session.fixed_hint = ("owner", 7, 4)

        class NoMapWait:
            def clear(self):
                raise AssertionError("fresh cell owner entered historical two-map wait")

        session._map_seen = NoMapWait()

        loop = asyncio.get_running_loop()
        pending = loop.create_future()
        entered = asyncio.Event()
        pauses = []

        def pause(request):
            pauses.append(request)
            result = loop.create_future()
            result.set_result(NS(status=True))
            return result

        def serialize(request):
            entered.set()
            return pending

        def client(call):
            return NS(
                service_is_ready=lambda: True,
                call_async=call,
                remove_pending_request=lambda _: None,
            )

        session._pause = client(pause)
        session._serialize = client(serialize)
        published = []
        session._scan = None
        session._publisher = NS(publish=published.append)
        with tempfile.TemporaryDirectory() as root, self.assertRaises(SlamError):
            saving = asyncio.create_task(session.checkpoint(Path(root) / "cut"))
            await asyncio.wait_for(entered.wait(), 1)
            session.forward_scan("during capture")
            pending.set_result(NS(result=0, RESULT_SUCCESS=0))
            await saving
        self.assertEqual(published, ["during capture"])
        self.assertEqual(pauses, [])
        self.assertTrue(session._forwarding)

    async def test_timeout_keeps_one_native_capture_until_actual_reply(self):
        session = self.session(True)
        session.fixed_hint = ("owner", 7, 4)
        loop = asyncio.get_running_loop()
        calls = []

        def start(request):
            pending = loop.create_future()
            calls.append((Path(request.filename), pending))
            return pending

        def pause(request):
            pending = loop.create_future()
            pending.set_result(NS(status=True))
            return pending

        session._pause = NS(
            service_is_ready=lambda: True, call_async=pause, remove_pending_request=lambda _: None
        )
        session._serialize = NS(
            service_is_ready=lambda: True, call_async=start, remove_pending_request=lambda _: None
        )
        session._io.config.service_timeout = 0.01
        with tempfile.TemporaryDirectory() as root:
            storage = MapStorage(Path(root))
            storage.open()
            catalog = storage.change("a", Receipt("a", "a", 1), create=("a", "First"))
            mapping = Mapping(storage, NS(active=None), catalog)
            mapping._select(catalog, session, None)
            with self.assertLogs("minimal_vehicle.mapping", level="ERROR") as logged:
                await mapping._save_latest()
            self.assertIn("native capture timed out", logged.output[0])
            abandoned, pending = calls[0]
            self.assertTrue(abandoned.parent.is_dir())
            with self.assertRaises(SlamError):
                await session.checkpoint(Path(root) / "second")
            self.assertEqual(len(calls), 1)
            # A late SDK reply may still write to its unique prefix after selection changes.
            catalog = storage.change("b", Receipt("b", "b", 2), create=("b", "Second"))
            replacement = self.session(True)
            mapping._select(catalog, replacement, None)
            self.assertIsNone(mapping._save_timer)
            graph_files(abandoned)[0].write_bytes(b"late graph")
            pending.set_result(NS(result=0, RESULT_SUCCESS=0))
            for _ in range(4):
                await asyncio.sleep(0)
            self.assertFalse(abandoned.parent.exists())
            await mapping._save_latest()
            self.assertIsNone(mapping._saved_fixed)
            self.assertTrue(
                all(entry.checkpoint_id is None for entry in storage.open().entries.values())
            )
            with self.assertRaisesRegex(SlamError, "timed out"):
                await session.checkpoint(Path(root) / "third")
            self.assertEqual(len(calls), 2)
            calls[1][1].set_exception(RuntimeError("client lost the reply"))
            for _ in range(4):
                await asyncio.sleep(0)
            self.assertIsNotNone(session.pending_serialization)
            session._process.returncode = 1
            session._process.wait = lambda: asyncio.sleep(0)
            await session._watch_exit()
            await asyncio.sleep(0)
            self.assertIsNone(session.pending_serialization)

    async def test_historical_stock_owner_keeps_original_map_wait(self):
        session = self.session(False)

        class MapWait:
            count = 0

            def clear(self):
                pass

            async def wait(self):
                self.count += 1

        session._map_seen = MapWait()

        async def call(client, request):
            return NS(status=True) if client is session._pause else NS(result=0, RESULT_SUCCESS=0)

        session._call = call
        with tempfile.TemporaryDirectory() as root:
            captured = await session.checkpoint(Path(root) / "cut")
        self.assertIs(captured, session.latest)
        self.assertEqual(session._map_seen.count, 2)

    async def test_cell_receipt_wakes_only_for_durable_high_water(self):
        session = self.session(None)
        event = dict(
            kind="scan",
            fixed=True,
            cell_owner=True,
            reference_generation="owner",
            graph_sequence=7,
            evidence_revision=10,
            persistent_revision=4,
        )
        session._receive_fixed(NS(data=json.dumps(event)))
        await asyncio.sleep(0)
        self.assertTrue(session.cell_owner)
        self.assertEqual(session.fixed_hint, ("owner", 7, 4))
        self.assertEqual(len(session.wakes), 1)
        event["evidence_revision"] = 11
        session._receive_fixed(NS(data=json.dumps(event)))
        await asyncio.sleep(0)
        self.assertEqual(len(session.wakes), 1)
        event.update(evidence_revision=12, persistent_revision=5)
        session._receive_fixed(NS(data=json.dumps(event)))
        await asyncio.sleep(0)
        self.assertEqual(len(session.wakes), 2)

    async def test_historical_fixed_changes_keep_sdk_map_coalescing(self):
        session = self.session(False)
        session._store_fixed(("old-owner", 1, 1))
        session._store_fixed(("old-owner", 1, 2))
        self.assertEqual(len(session.wakes), 1)
        session._store_grid(session.latest)
        self.assertEqual(len(session.wakes), 2)


@unittest.skipUnless(
    os.getenv("MV_CELL_CUT"), "requires an explicitly generated current native v3 cut"
)
class NativeCellCaptureTests(unittest.TestCase):
    def test_native_same_cut_installs_v3_pair_and_rejects_candidate_archive(self):
        source = Path(os.environ["MV_CELL_CUT"])
        live = decode_cell_display(source.with_suffix(".display").read_bytes())
        self.assertIn(3, live.cells)
        self.assertNotIn(4, live.cells)
        self.assertEqual(cell_raster(live).version, 2)
        with tempfile.TemporaryDirectory() as root:
            prefix = Path(root) / "cut"
            payload = source.with_suffix(".fixed").read_bytes()
            pixels = source.with_suffix(".fixed-grid").read_bytes()
            self.assertTrue({1, 2, 4}.issubset(pixels))
            graph, scans = graph_files(prefix)
            graph.write_bytes(b"owner-supplied SDK graph fixture")
            scans.write_bytes(b"owner-supplied SDK scan data fixture")
            prefix.with_suffix(".fixed").write_bytes(payload)
            prefix.with_suffix(".fixed-grid").write_bytes(pixels)

            def receipt():
                prefix.with_suffix(".fixed-proof").write_bytes(
                    b"".join(
                        sha256(p.read_bytes()).digest()
                        for p in (
                            prefix.with_suffix(".fixed"),
                            graph,
                            scans,
                            prefix.with_suffix(".fixed-grid"),
                        )
                    )
                )

            receipt()
            capture = FixedCapture.read(prefix)
            self.assertEqual(capture.raster.geometry.resolution, 0.03)
            self.assertEqual(capture.raster.version, 2)
            storage = MapStorage(Path(root) / "storage")
            storage.open()
            catalog = storage.change(
                "map", Receipt("create", "create", 1), create=("map", "Cell map")
            )
            wrong = bytearray(pixels)
            wrong[0] = 3
            with self.assertRaises(ValueError):
                storage.save_fixed(
                    "map",
                    Raster.build(capture.raster.geometry, wrong, version=2),
                    prefix,
                    capture.fixed,
                    expected_generation=catalog.generation,
                    expected_checkpoint_id=None,
                )
            wrong[0] = 1
            with self.assertRaises(ValueError):
                storage.save_fixed(
                    "map",
                    Raster.build(capture.raster.geometry, wrong, version=2),
                    prefix,
                    capture.fixed,
                    expected_generation=catalog.generation,
                    expected_checkpoint_id=None,
                )
            self.assertIsNone(storage.open().entries["map"].checkpoint_id)
            storage.save_fixed(
                "map",
                capture.raster,
                prefix,
                capture.fixed,
                expected_generation=catalog.generation,
                expected_checkpoint_id=None,
            )
            restored = storage.read_checkpoint("map")
            self.assertEqual(restored.fixed.payload, payload)
            self.assertEqual(restored.grid_id, capture.raster.grid_id)
            with storage._connect(write=True) as db:
                db.execute("""CREATE TRIGGER reject_cell_install
                              BEFORE UPDATE OF checkpoint_key ON maps
                              BEGIN SELECT RAISE(ABORT, 'fixture cell install failure'); END""")
            with self.assertRaises(sqlite3.IntegrityError):
                storage.save_fixed(
                    "map",
                    capture.raster,
                    prefix,
                    capture.fixed,
                    expected_generation=catalog.generation,
                    expected_checkpoint_id=restored.checkpoint_id,
                )
            self.assertEqual(storage.read_checkpoint("map"), restored)
            malformed = bytearray(payload)
            malformed[8:12] = pack("<I", 2)  # 3cm bytes can never masquerade as v2/5cm.
            prefix.with_suffix(".fixed").write_bytes(malformed)
            receipt()
            with self.assertRaises(ValueError):
                FixedCapture.read(prefix)
            prefix.with_suffix(".fixed").write_bytes(payload)
            # All hashes still agree, but a C class may never enter the durable cut.
            candidate = bytearray(pixels)
            candidate[0] = 3
            prefix.with_suffix(".fixed-grid").write_bytes(candidate)
            receipt()
            with self.assertRaises(ValueError):
                FixedCapture.read(prefix)


if __name__ == "__main__":
    unittest.main()
