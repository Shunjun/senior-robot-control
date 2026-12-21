import json
import os
import sqlite3
import tempfile
import unittest
from contextlib import contextmanager
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from struct import pack
from unittest.mock import patch

from minimal_vehicle import checkpoint_files as checkpoint_module
from minimal_vehicle import map_storage as storage_module
from minimal_vehicle.map_storage import MapStorage, Receipt, graph_files
from minimal_vehicle.observation_journal import ObservationJournal
from minimal_vehicle.raster import Geometry, Raster
from minimal_vehicle.stable_checkpoint import (
    RECORD_HEADER,
    FixedCapture,
    FixedCheckpoint,
    FixedCutProof,
    observation_metadata,
    verify_observation_context,
)


class ObservationCheckpointTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.storage = MapStorage(self.root)
        self.storage.open()
        self.storage.change("a", Receipt("create", "create", 1), create=("a", "A"))
        self.prefix = self.root / "capture"
        self.graph, self.scans = graph_files(self.prefix)
        self.graph.write_bytes(b"graph cut")
        self.scans.write_bytes(b"scan cut")
        self.raster = Raster.build(Geometry(1, 1, 0.03, 0.0, 0.0, 0.0), b"\x00", version=2)
        self.journal = ObservationJournal(self.root, "a", 0, max_bytes=100_000)
        self.journal.append(1, [b"one", b"two", b"three", b"four"])

    def fixed(self, version=3):
        # Minimal cell envelope for storage proof validation, without SDK activity.
        reference, anchor = b"reference", b"a" * 64
        metadata = pack("<I", len(reference)) + reference + pack("<I", len(anchor)) + anchor
        body = pack("<ddd4q4Q3I", 0.03, 0.0, 0.0, 0, 0, 1, 1, 0, 0, 0, 0xAF63BD4C8601B7DF, 0, 0, 0)
        payload = pack("<8sIQQ", b"MVFIXED\0", version, 28 + len(metadata) + len(body), 1)
        payload += metadata + body
        return FixedCheckpoint(
            payload,
            FixedCutProof(
                1,
                reference.decode(),
                anchor.decode(),
                sha256(self.graph.read_bytes()).digest(),
                sha256(self.scans.read_bytes()).digest(),
                sha256(payload).digest(),
            ),
        )

    def test_cell_projection_versions(self):
        for version in (3, 4):
            fixed = self.fixed(version)
            self.assertEqual(fixed.format_version, version)
            fixed.validate(self.graph.read_bytes(), self.scans.read_bytes())
            fixed.validate_raster(self.raster)
        with self.assertRaises(ValueError):
            self.fixed(5).validate_raster(self.raster)

    def test_bound_depth_receipt_rejects_changed_pixel_and_candidate(self):
        for pixel in (0x34, 0x13, 0x40):
            original = self.fixed(5)
            payload = bytearray(original.payload)
            checksum = 14695981039346656037
            for byte in (5, 4, pixel):
                checksum = ((checksum ^ byte) * 1099511628211) & ((1 << 64) - 1)
            payload[-20:-12] = pack("<Q", checksum)
            payload.extend((4, pixel))
            payload[12:20] = pack("<Q", len(payload))
            self.prefix.with_suffix(".fixed").write_bytes(payload)

            def write_grid(value, payload=payload, original=original):
                grid = bytes([value])
                self.prefix.with_suffix(".fixed-grid").write_bytes(grid)
                self.prefix.with_suffix(".fixed-proof").write_bytes(
                    sha256(payload).digest()
                    + original.proof.posegraph_sha256
                    + original.proof.scan_data_sha256
                    + sha256(grid).digest()
                )

            write_grid(pixel)
            if pixel != 0x34:
                with self.assertRaises(ValueError):
                    FixedCapture.read(self.prefix)
                continue
            capture = FixedCapture.read(self.prefix)
            self.assertEqual(capture.raster.cells_view().item(), 4)
            self.assertEqual(capture.raster.depth_view().item(), 3)
            self.assertEqual(capture.fixed.restore_raster(), capture.raster)
            write_grid(0x24)
            with self.assertRaises(ValueError):
                FixedCapture.read(self.prefix)

    def save(self, watermark, *, expected=None, selection=1):
        return self.storage.save_fixed(
            "a",
            self.raster,
            self.prefix,
            self.fixed(),
            expected_checkpoint_id=expected,
            expected_generation=selection,
            observation_cut=self.journal.synced_cut(watermark),
        )

    @staticmethod
    def sealed_record(encoded):
        raw = RECORD_HEADER.pack(b"MVOBSRC\0", 3, 1, len(encoded), 1, 1, 1) + encoded + b"xyz"
        return raw + sha256(raw).digest()

    def runtime_capture(self):
        # A one-pixel persistent cut and a separately authenticated opaque runtime.
        fixed = self.fixed().payload
        grid = pack("<ddd4q4Q3I", 0.03, 0, 0, 0, 0, 1, 1, 0, 1, 0, 0xAF63BD4C8601B7DF, 0, 0, 0)
        fixed = fixed[:8] + pack("<I", 3) + fixed[12 : -len(grid)] + grid
        runtime = b"opaque evidence window at W=1"
        pixels = bytes([0])
        for suffix, body in ((".fixed", fixed), (".fixed-grid", pixels), (".runtime", runtime)):
            self.prefix.with_suffix(suffix).write_bytes(body)
        digests = [
            sha256(p).digest()
            for p in (fixed, self.graph.read_bytes(), self.scans.read_bytes(), pixels)
        ]
        self.prefix.with_suffix(".fixed-proof").write_bytes(b"".join(digests))
        owner = "00000000-0000-4000-8000-000000000001"
        meta = dict(
            source_stamp_ns=100,
            source="driver",
            circle=42,
            prediction_source="ekf",
            prediction_version=13,
            algorithm_version=1,
            sensor_frame="laser",
            body_frame="body",
            projection_bins=900,
            installation_hex="00" * 60,
            laser_frame="mv_circle_end_projection",
            owner_id=owner,
            map_id="a",
            content_generation=0,
            reference_generation="reference",
            anchor_digest="a" * 64,
            graph_after=1,
            evidence_after=1,
            continuation={},
            fixed_status=0,
            error="",
            evidence_epoch_id=owner,
        )
        encoded = json.dumps(meta).encode()
        record = self.sealed_record(encoded)
        receipt = dict(
            record_sha256=sha256(record).hexdigest(),
            version=3,
            owner_id=owner,
            map_id="a",
            content_generation=0,
            reference_generation="reference",
            watermark=1,
            assigned_through=1,
            acked_through=0,
            poisoned=False,
            continuation={},
            context_hex=encoded.hex(),
            context_sha256=sha256(encoded).hexdigest(),
            runtime_bytes=len(runtime),
            proof_sha256=dict(
                fixed=digests[0].hex(),
                posegraph=digests[1].hex(),
                data=digests[2].hex(),
                fixed_grid=digests[3].hex(),
                runtime=sha256(runtime).hexdigest(),
            ),
        )
        self.prefix.with_suffix(".journal-cut").write_text(json.dumps(receipt))
        return record, runtime

    def test_rejected_tail_requires_versioned_consistent_terminal(self):
        from minimal_vehicle.slam_io import SealedObservations

        self.runtime_capture()
        path = self.prefix.with_suffix(".journal-cut")
        cut = json.loads(path.read_bytes())
        base = json.loads(bytes.fromhex(cut["context_hex"]))
        for registered in (False, True):
            valid = dict(
                base,
                fixed_protocol=1,
                fixed_status=3,
                fixed_rejection="raster_extent",
                sdk_callback_entered=True,
                receipted_replay=False,
                sdk_registered=registered,
                sdk_addscan_entered=registered,
                sdk_unique_id=0 if registered else -1,
                sdk_anchor_count=1,
                legacy=False,
                graph_before=0 if registered else 1,
                evidence_before=1,
                persistent_before=1,
                persistent_after=1,
                persistent_state_sha256="b" * 64,
                source_stamp_ns=10,
                sampled_steady_ns=11,
                continuation=dict(
                    basis=dict(anchor_id=0),
                    gate_calls=1,
                    gate_stamp_ns=10,
                    source_stamp_ns=10,
                    sampled_steady_ns=11,
                ),
            )
            old = valid.copy()
            del old["fixed_protocol"], old["fixed_rejection"]
            for meta in (
                valid,
                old,
                dict(valid, fixed_rejection="other"),
                dict(valid, sdk_unique_id=4),
                dict(valid, persistent_after=2),
                dict(valid, error="SDK failed"),
                dict(valid, fixed_status=0),
            ):
                encoded = json.dumps(meta).encode()
                record = self.sealed_record(encoded)
                batch = dict(
                    version=1,
                    owner_id=meta["owner_id"],
                    first_sequence=1,
                    last_sequence=1,
                    batch_sha256=sha256(pack("<QI", 1, len(record)) + record).hexdigest(),
                    records=[dict(sequence=1, payload_hex=record.hex())],
                )
                self.assertEqual(
                    SealedObservations.decode(json.dumps(batch)).poisoned, meta is not valid
                )
                cut.update(
                    continuation=meta["continuation"],
                    context_hex=encoded.hex(),
                    record_sha256=sha256(record).hexdigest(),
                    context_sha256=sha256(encoded).hexdigest(),
                )
                path.write_text(json.dumps(cut))
                if meta is valid:
                    frozen = FixedCapture.read(self.prefix, journal=True)
                    frozen.journal_cut.bind_record(record)
                else:
                    with self.assertRaises(ValueError):
                        FixedCapture.read(self.prefix, journal=True)

    def test_compensated_record_seal_and_cut_bridge_are_independent(self):
        previous, _ = self.runtime_capture()
        path = self.prefix.with_suffix(".journal-cut")
        cut = json.loads(path.read_bytes())
        base = json.loads(bytes.fromhex(cut["context_hex"]))
        bridge = dict(
            id="a" * 32,
            previous="",
            parent="b" * 64,
            witness_sha256="c" * 64,
            through=1,
            stamp_ns=99,
            pose=[0.0, 0.1, 0.0],
        )
        reanchor = dict(
            bridge, parent=sha256(previous).hexdigest(), evidence_sha256="d" * 64, frames=3
        )
        del reanchor["witness_sha256"]
        for continuation in ({}, dict(bridge=bridge), dict(reanchor=reanchor)):
            meta = dict(
                base,
                continuation=continuation,
                evidence_epoch_id=reanchor["id"]
                if "reanchor" in continuation
                else base["evidence_epoch_id"],
                source_stamp_ns=100,
                source="driver",
                circle=42,
                prediction_source="ekf",
                prediction_version=13,
                algorithm_version=1,
                sensor_frame="laser",
                body_frame="body",
                projection_bins=900,
                installation_hex="00" * 60,
                laser_frame="mv_circle_end_projection",
            )
            encoded = json.dumps(meta).encode()
            prefix = RECORD_HEADER.pack(b"MVOBSRC\0", 3, 2, len(encoded), 5, 1, 1)
            data = prefix + encoded + b"sweepol"
            record = data + sha256(data).digest()
            cut.update(
                version=5 if "reanchor" in continuation else 4 if continuation else 3,
                continuation=continuation,
                context_hex=encoded.hex(),
                context_sha256=sha256(encoded).hexdigest(),
                record_sha256=sha256(record).hexdigest(),
                watermark=2,
                assigned_through=2,
            )
            path.write_text(json.dumps(cut))
            frozen = FixedCapture.read(self.prefix, journal=True)
            context = frozen.journal_cut.bind_record(record)
            verify_observation_context(context, frozen.fixed, 2)
            self.assertEqual(observation_metadata(record, 2), meta)
            if cut["version"] == 5:
                archive = MapStorage(self.root / "anchor-db")
                archive.open()
                archive.change("a", Receipt("new", "create", 1), create=("a", "A"))
                log = archive.open_journal("a")
                log.append(1, [previous, record])
                archive.save_fixed(
                    "a",
                    frozen.raster,
                    self.prefix,
                    frozen.fixed,
                    expected_checkpoint_id=None,
                    expected_generation=1,
                    observation_cut=log.synced_cut(2),
                    observation_context=context,
                )
                reopened = MapStorage(self.root / "anchor-db")
                reopened.open()
                restored = reopened.read_checkpoint("a")
                self.assertEqual(restored.observation_context, context)
                self.assertEqual(
                    verify_observation_context(context, restored.fixed, 2), frozen.journal_cut
                )
            for index in (8, 20, record.index(b"driver"), len(data) - 6, len(data) - 1, -1):
                bad = bytearray(record)
                bad[index] ^= 1
                with self.assertRaises(ValueError):
                    observation_metadata(bytes(bad), 2)
            invalid = data.replace(b'"algorithm_version": 1', b'"algorithm_version": 2')
            with self.assertRaises(ValueError):
                observation_metadata(invalid + sha256(invalid).digest(), 2)
            terrain = invalid[:8] + (4).to_bytes(4, "little") + invalid[12:]
            with self.assertRaises(ValueError):
                observation_metadata(terrain + sha256(terrain).digest(), 2)
            for stamp in (99, 101):
                encoded = json.dumps(
                    dict(
                        meta,
                        algorithm_version=2,
                        depth_generation=0,
                        depth_through_ns=stamp,
                        map_write_version=5,
                    )
                ).encode()
                prefix = RECORD_HEADER.pack(b"MVOBSRC\0", 4, 2, len(encoded), 5, 1, 1)
                terrain = prefix + encoded + b"sweepol"
                sealed = terrain + sha256(terrain).digest()
                if stamp > 100:
                    with self.assertRaises(ValueError):
                        observation_metadata(sealed, 2)
                else:
                    self.assertEqual(observation_metadata(sealed, 2)["algorithm_version"], 2)
            other = data.replace(b"sweep", b"other")
            with self.assertRaises(ValueError):
                frozen.journal_cut.bind_record(other + sha256(other).digest())

    def test_runtime_member_is_authenticated_before_and_after_sql_commit(self):
        record, runtime = self.runtime_capture()
        try:
            frozen = FixedCapture.read(self.prefix, journal=True)
        except ValueError as error:
            self.fail(f"complete runtime cut must be accepted: {error}")
        context = frozen.journal_cut.bind_record(record)
        # Real journal synchronization for the same terminal source in a fresh map.
        archive = MapStorage(self.root / "runtime-db")
        archive.open()
        archive.change("a", Receipt("new", "create", 1), create=("a", "A"))
        journal = archive.open_journal("a")
        journal.append(1, [record])

        def commit(key):
            return archive.save_fixed(
                "a",
                frozen.raster,
                self.prefix,
                frozen.fixed,
                expected_checkpoint_id=key,
                expected_generation=1,
                observation_cut=journal.synced_cut(1),
                observation_context=context,
            )

        path = self.prefix.with_suffix(".runtime")
        for invalid in (None, runtime[:-1], b"x" * len(runtime)):
            if invalid is None:
                path.unlink()
            else:
                path.write_bytes(invalid)
            with self.assertRaises((ValueError, OSError)):
                commit(None)
            self.assertIsNone(archive.open().entries["a"].checkpoint_id)
        path.write_bytes(runtime)
        install = archive._files.install

        def corrupt_installed(key, members):
            paths = install(key, members)
            (archive._files.directory / key / "map.runtime").write_bytes(b"z" * len(runtime))
            return paths

        with patch.object(archive._files, "install", side_effect=corrupt_installed):
            with self.assertRaises(ValueError):
                commit(None)
        self.assertIsNone(archive.open().entries["a"].checkpoint_id)
        commit(None)
        previous = archive.read_checkpoint("a")
        group = archive._files.directory / previous.checkpoint_id
        self.assertEqual((group / "map.runtime").read_bytes(), runtime)
        self.assertEqual(previous.runtime, runtime)
        with archive.database.connect(write=True) as db:
            db.execute("""CREATE TRIGGER reject_runtime BEFORE UPDATE OF checkpoint_key ON maps
                       BEGIN SELECT RAISE(ABORT, 'runtime pointer'); END""")
        with self.assertRaises(sqlite3.IntegrityError):
            commit(previous.checkpoint_id)
        archive.open()
        self.assertEqual(archive.read_checkpoint("a"), previous)
        self.assertEqual(list(archive._files.directory.iterdir()), [group])
        for invalid in (None, b"x" * len(runtime)):
            member = group / "map.runtime"
            member.unlink(missing_ok=True)
            if invalid:
                member.write_bytes(invalid)
            with self.assertRaises((ValueError, OSError)):
                archive.read_checkpoint("a")
            with self.assertRaises((ValueError, OSError)):
                commit(previous.checkpoint_id)
        self.assertEqual(journal.read_after()[0].payload, record)

    def test_runtime_requires_bounded_regular_file_and_source_epoch(self):
        _, runtime = self.runtime_capture()
        path = self.prefix.with_suffix(".journal-cut")
        original = json.loads(path.read_bytes())
        for length in (0, True, 32 * 1024**2 + 1):
            path.write_text(json.dumps(dict(original, runtime_bytes=length)))
            with self.assertRaisesRegex(ValueError, "runtime"):
                FixedCapture.read(self.prefix, journal=True)
        meta = json.loads(bytes.fromhex(original["context_hex"]))
        del meta["evidence_epoch_id"]
        missing = json.dumps(meta).encode()
        path.write_text(
            json.dumps(
                dict(
                    original, context_hex=missing.hex(), context_sha256=sha256(missing).hexdigest()
                )
            )
        )
        with self.assertRaisesRegex(ValueError, "terminal context"):
            FixedCapture.read(self.prefix, journal=True)
        path.write_text(json.dumps(original))
        member = self.prefix.with_suffix(".runtime")
        member.unlink()
        foreign = self.root / "foreign-window"
        foreign.write_bytes(runtime)
        member.symlink_to(foreign)
        with self.assertRaises((OSError, ValueError)):
            FixedCapture.read(self.prefix, journal=True)

    def test_legacy_group_cleanup_preserves_unclaimed_runtime(self):
        self.save(1)
        group = self.root / "map-files" / self.storage.read_checkpoint("a").checkpoint_id
        extra = group / "map.runtime"
        extra.write_bytes(b"not claimed by historical owner")
        self.save(2, expected=group.name)
        self.assertTrue(extra.is_file())

    def test_committed_cut_reopens_and_skips_only_verified_prefix_before_collection(self):
        self.save(2)
        saved = self.storage.read_checkpoint("a")
        self.assertEqual(saved.observation_cut, self.journal.synced_cut(2))
        group = self.root / "map-files" / saved.checkpoint_id
        self.assertTrue((group / "map.observation-cut").is_file())
        batch = next(self.journal.directory.glob("*.batch"))
        before = batch.read_bytes()
        reopened = MapStorage(self.root)
        reopened.open()
        cut = reopened.read_checkpoint("a").observation_cut
        journal = ObservationJournal(
            self.root,
            cut.map_id,
            cut.generation,
            max_bytes=100_000,
            committed_baseline=cut.watermark,
        )
        self.assertEqual([r.sequence for r in journal.read_after()], [3, 4])
        self.assertEqual(journal.collect(cut.watermark), 0)
        self.assertEqual(batch.read_bytes(), before)  # Crossing batch survives.

    def test_all_four_members_and_directories_are_synced_before_sql_pointer_update(self):
        events = []
        real_fsync, real_connect = os.fsync, self.storage._connect

        def synced(descriptor):
            real_fsync(descriptor)
            info = os.fstat(descriptor)
            events.append(("fsync", info.st_dev, info.st_ino))

        def traced(sql):
            if sql.lstrip().upper().startswith("UPDATE MAPS SET"):
                events.append(("pointer",))

        @contextmanager
        def connected(*, write=False):
            with real_connect(write=write) as db:
                db.set_trace_callback(traced)
                yield db

        with (
            patch.object(os, "fsync", side_effect=synced),
            patch.object(self.storage, "_connect", side_effect=connected),
        ):
            self.save(2)
        saved = self.storage.read_checkpoint("a")
        group = self.root / "map-files" / saved.checkpoint_id
        pointer = events.index(("pointer",))
        for path in (*group.iterdir(), group, group.parent):
            info = path.stat()
            self.assertLess(events.index(("fsync", info.st_dev, info.st_ino)), pointer)
        self.assertEqual((group / "map.observation-cut").stat().st_size, 188)

    def test_real_sqlite_trigger_failure_retains_previous_group_and_all_incremental_bytes(self):
        self.save(1)
        previous = self.storage.read_checkpoint("a")
        batch = next(self.journal.directory.glob("*.batch"))
        before = batch.read_bytes()
        with self.storage.database.connect(write=True) as db:
            db.execute("""CREATE TRIGGER reject_cut BEFORE UPDATE OF checkpoint_key ON maps
                       BEGIN SELECT RAISE(ABORT, 'injected publication failure'); END""")
        with self.assertRaises(sqlite3.IntegrityError):
            self.save(3, expected=previous.checkpoint_id)
        self.assertEqual(self.storage.read_checkpoint("a"), previous)
        reopened = MapStorage(self.root)
        reopened.open()
        self.assertEqual(reopened.read_checkpoint("a"), previous)
        self.assertEqual(batch.read_bytes(), before)
        self.assertEqual([r.sequence for r in self.journal.read_after(1)], [2, 3, 4])
        self.assertEqual(
            {p.name for p in (self.root / "map-files").iterdir()}, {previous.checkpoint_id}
        )

    def test_failed_directory_sync_does_not_publish_new_watermark(self):
        self.save(1)
        previous = self.storage.read_checkpoint("a")
        with patch("minimal_vehicle.checkpoint_files.sync_directory", side_effect=OSError("sync")):
            with self.assertRaises(OSError):
                self.save(3, expected=previous.checkpoint_id)
        self.assertEqual(self.storage.read_checkpoint("a"), previous)
        self.assertEqual([r.sequence for r in self.journal.read_after(1)], [2, 3, 4])

    def test_deferred_trigger_constraint_fails_at_commit_and_rolls_back_whole_pair(self):
        self.save(1)
        previous = self.storage.read_checkpoint("a")
        with self.storage.database.connect(write=True) as db:
            db.execute("""CREATE TRIGGER fail_cut_commit AFTER UPDATE OF checkpoint_key ON maps
                       BEGIN INSERT INTO map_operations(operation_id,map_id,command,
                       selection_generation) VALUES ('invalid', 'missing-map', 'save', 1); END""")
        real_connect = self.storage._connect
        uncommitted_keys = []

        @contextmanager
        def deferred_connect(*, write=False):
            with real_connect(write=write) as db:
                if write:
                    db.execute("PRAGMA defer_foreign_keys=ON")
                yield db
                if write:
                    uncommitted_keys.append(
                        db.execute("SELECT checkpoint_key FROM maps WHERE id='a'").fetchone()[0]
                    )

        with patch.object(self.storage, "_connect", side_effect=deferred_connect):
            with self.assertRaises(sqlite3.IntegrityError):
                self.save(3, expected=previous.checkpoint_id)
        self.assertEqual(len(uncommitted_keys), 1)
        self.assertNotEqual(uncommitted_keys[0], previous.checkpoint_id)
        self.assertEqual(self.storage.read_checkpoint("a"), previous)
        reopened = MapStorage(self.root)
        reopened.open()
        self.assertEqual(reopened.read_checkpoint("a"), previous)
        self.assertEqual([r.sequence for r in self.journal.read_after(1)], [2, 3, 4])

    def test_legacy_group_has_no_observation_watermark(self):
        self.storage.save_fixed(
            "a",
            self.raster,
            self.prefix,
            self.fixed(),
            expected_checkpoint_id=None,
            expected_generation=1,
        )
        saved = self.storage.read_checkpoint("a")
        group = self.root / "map-files" / saved.checkpoint_id
        self.assertEqual((group / ".owner").read_bytes(), checkpoint_module._OWNER)
        self.assertIsNone(saved.observation_cut)
        self.assertEqual([r.sequence for r in self.journal.read_after()], [1, 2, 3, 4])

    def test_graph_only_group_preserves_exact_rollback_compatible_owner(self):
        self.storage.save("a", self.raster, self.prefix, expected_generation=1)
        saved = self.storage.read_checkpoint("a")
        group = self.root / "map-files" / saved.checkpoint_id
        self.assertEqual((group / ".owner").read_bytes(), checkpoint_module._OWNER)
        self.assertIsNone(saved.observation_cut)

    def test_explicit_zero_cut_differs_from_absent_legacy_coverage(self):
        self.save(0)
        saved = self.storage.read_checkpoint("a")
        self.assertIsNotNone(saved.observation_cut)
        self.assertEqual(saved.observation_cut.watermark, 0)
        self.assertEqual([r.sequence for r in self.journal.read_after(0)], [1, 2, 3, 4])

    def test_missing_required_sidecar_fails_read_and_next_save_without_changing_sources(self):
        self.save(2)
        saved = self.storage.read_checkpoint("a")
        group = self.root / "map-files" / saved.checkpoint_id
        (group / "map.observation-cut").unlink()
        before = {path.name: path.read_bytes() for path in group.iterdir()}
        journal_before = {p.name: p.read_bytes() for p in self.journal.directory.iterdir()}
        with self.assertRaises((OSError, ValueError)):
            self.storage.read_checkpoint("a")
        with self.assertRaises((OSError, ValueError)):
            self.save(3, expected=saved.checkpoint_id)
        self.assertEqual({p.name: p.read_bytes() for p in group.iterdir()}, before)
        self.assertEqual(
            {p.name: p.read_bytes() for p in self.journal.directory.iterdir()}, journal_before
        )
        self.assertEqual({p.name for p in group.parent.iterdir()}, {saved.checkpoint_id})
        with self.storage.database.connect() as db:
            self.assertEqual(
                db.execute("SELECT checkpoint_key FROM maps WHERE id='a'").fetchone()[0],
                saved.checkpoint_id,
            )

    def test_existing_coverage_cannot_regress_or_be_omitted(self):
        self.save(2)
        saved = self.storage.read_checkpoint("a")
        group = self.root / "map-files" / saved.checkpoint_id
        before = {p.name: p.read_bytes() for p in group.iterdir()}
        journal_before = {p.name: p.read_bytes() for p in self.journal.directory.iterdir()}
        with self.assertRaises(ValueError):
            self.save(1, expected=saved.checkpoint_id)
        with self.assertRaises(ValueError):
            self.storage.save_fixed(
                "a",
                self.raster,
                self.prefix,
                self.fixed(),
                expected_checkpoint_id=saved.checkpoint_id,
                expected_generation=1,
            )
        self.assertEqual(self.storage.read_checkpoint("a"), saved)
        self.assertEqual({p.name: p.read_bytes() for p in group.iterdir()}, before)
        self.assertEqual(
            {p.name: p.read_bytes() for p in self.journal.directory.iterdir()}, journal_before
        )
        self.assertEqual({p.name for p in group.parent.iterdir()}, {saved.checkpoint_id})

    def test_cut_checksum_cannot_replace_the_owner_binding(self):
        self.save(2)
        saved = self.storage.read_checkpoint("a")
        path = self.root / "map-files" / saved.checkpoint_id / "map.observation-cut"
        # Fully valid cut bytes and their own checksum, but a different W.
        path.write_bytes(
            storage_module._observation_cut_bytes(
                self.journal.synced_cut(3), saved.posegraph, saved.scan_data, saved.fixed.payload
            )
        )
        with self.assertRaises(ValueError):
            self.storage.read_checkpoint("a")
        with self.assertRaises(ValueError):
            self.save(3, expected=saved.checkpoint_id)

    def test_owner_is_bound_to_its_group_and_truncation_never_becomes_legacy(self):
        self.save(2)
        saved = self.storage.read_checkpoint("a")
        group = self.root / "map-files" / saved.checkpoint_id
        owner = group / ".owner"
        original = owner.read_bytes()
        for value in (
            b"",
            original[:-1],
            checkpoint_module._owner_bytes("f" * 32, (group / "map.observation-cut").read_bytes()),
        ):
            with self.subTest(size=len(value)):
                owner.write_bytes(value)
                with self.assertRaises(ValueError):
                    self.storage.read_checkpoint("a")
                with self.assertRaises(ValueError):
                    self.save(3, expected=saved.checkpoint_id)
        owner.write_bytes(original)
        self.assertEqual(self.storage.read_checkpoint("a"), saved)

    def test_nonregular_cut_and_owner_are_rejected_without_opening_a_fifo_for_input(self):
        self.save(2)
        saved = self.storage.read_checkpoint("a")
        group = self.root / "map-files" / saved.checkpoint_id
        for name in ("map.observation-cut", ".owner"):
            path = group / name
            original = path.read_bytes()
            for kind in ("fifo", "directory"):
                with self.subTest(member=name, kind=kind):
                    path.unlink()
                    if kind == "fifo":
                        os.mkfifo(path)
                    else:
                        path.mkdir()
                    with self.assertRaises(ValueError):
                        self.storage.read_checkpoint("a")
                    with self.assertRaises(ValueError):
                        self.save(3, expected=saved.checkpoint_id)
                    if kind == "fifo":
                        path.unlink()
                    else:
                        path.rmdir()
                    path.write_bytes(original)
        self.assertEqual(self.storage.read_checkpoint("a"), saved)

    def test_selection_keeps_monotonic_fence_but_clear_allows_zero_in_new_content(self):
        self.save(2)
        saved = self.storage.read_checkpoint("a")
        self.storage.change("a", Receipt("reselect", "select", 7))
        with self.assertRaises(ValueError):
            self.save(1, expected=saved.checkpoint_id, selection=7)
        self.save(2, expected=saved.checkpoint_id, selection=7)  # Equal W remains valid.
        same = self.storage.read_checkpoint("a")
        self.save(3, expected=same.checkpoint_id, selection=7)
        self.storage.clear("a", Receipt("new-content", "clear", 8), expected_generation=7)
        old_journal = {p.name: p.read_bytes() for p in self.journal.directory.iterdir()}
        old_directory = self.journal.directory
        self.journal = ObservationJournal(self.root, "a", 1, max_bytes=100_000)
        self.save(0, selection=8)
        self.assertEqual(self.storage.read_checkpoint("a").observation_cut.generation, 1)
        self.assertEqual(self.storage.read_checkpoint("a").observation_cut.watermark, 0)
        self.assertEqual({p.name: p.read_bytes() for p in old_directory.iterdir()}, old_journal)

    def test_previous_watermark_check_does_not_open_old_graph_data_or_fixed(self):
        self.graph.write_bytes(b"old graph" * 131072)
        self.scans.write_bytes(b"old scans" * 131072)
        self.save(2)
        saved = self.storage.read_checkpoint("a")
        group = self.root / "map-files" / saved.checkpoint_id
        forbidden = {group / name for name in ("map.posegraph", "map.data", "map.fixed")}
        # New captures differ from the prior large files; only old small metadata is needed.
        self.graph.write_bytes(b"new graph" * 1000)
        self.scans.write_bytes(b"new scans" * 1000)
        real_path_open, real_os_open = Path.open, os.open

        def guarded_path_open(path, *args, **kwargs):
            self.assertNotIn(path.resolve(), {p.resolve() for p in forbidden})
            return real_path_open(path, *args, **kwargs)

        def guarded_os_open(path, *args, **kwargs):
            self.assertNotIn(Path(path).resolve(), {p.resolve() for p in forbidden})
            return real_os_open(path, *args, **kwargs)

        with (
            patch.object(Path, "open", guarded_path_open),
            patch.object(os, "open", side_effect=guarded_os_open),
        ):
            self.save(3, expected=saved.checkpoint_id)
        self.assertEqual(self.storage.read_checkpoint("a").observation_cut.watermark, 3)

    def test_owned_incomplete_stage_can_be_collected_even_when_required_cut_is_not_written(self):
        key = "f" * 32
        members = {
            "map.posegraph": b"partial graph",
            "map.data": b"partial scans",
            "map.fixed": self.fixed().payload,
            "map.observation-cut": b"not reached",
        }
        real_open = Path.open

        def interrupted_open(path, *args, **kwargs):
            if path.name == "map.observation-cut":
                raise OSError("injected interruption before sidecar write")
            return real_open(path, *args, **kwargs)

        with patch.object(Path, "open", interrupted_open), self.assertRaises(OSError):
            self.storage._files.install(key, members)
        stage = self.root / "map-files" / ("stage-" + key)
        self.assertTrue((stage / ".owner").is_file())
        self.assertFalse((stage / "map.observation-cut").exists())
        self.storage._files.recover(set())
        self.assertFalse(stage.exists())
        self.assertEqual([r.sequence for r in self.journal.read_after()], [1, 2, 3, 4])

    def test_cut_uses_content_generation_instead_of_selection_generation(self):
        self.storage.change("a", Receipt("select", "select", 7))
        self.save(2, selection=7)  # maps.generation is still zero.
        saved = self.storage.read_checkpoint("a")
        self.assertEqual(saved.observation_cut.generation, 0)
        self.storage.clear("a", Receipt("clear", "clear", 8), expected_generation=7)
        with self.assertRaises(ValueError):
            self.save(2, selection=8)

    def test_wrong_map_or_content_generation_is_rejected_before_installation(self):
        for cut in (
            replace(self.journal.synced_cut(), map_id="b"),
            replace(self.journal.synced_cut(), generation=1),
        ):
            with self.subTest(cut=cut), self.assertRaises(ValueError):
                self.storage.save_fixed(
                    "a",
                    self.raster,
                    self.prefix,
                    self.fixed(),
                    expected_checkpoint_id=None,
                    expected_generation=1,
                    observation_cut=cut,
                )
        self.assertEqual(list((self.root / "map-files").iterdir()), [])

    def test_cut_rejects_every_mismatched_proof_even_with_a_valid_sidecar_checksum(self):
        self.save(2)
        saved = self.storage.read_checkpoint("a")
        path = self.root / "map-files" / saved.checkpoint_id / "map.observation-cut"
        original = path.read_bytes()
        header = storage_module._CUT_HEADER
        fields = list(header.unpack(original[:-32]))
        # Version, maps.generation, map identity, posegraph, data, fixed hashes.
        for index in (1, 2, 4, 5, 6, 7):
            with self.subTest(field=index):
                changed = fields.copy()
                changed[index] = fields[index] + 1 if index in (1, 2) else b"\x00" * 32
                payload = header.pack(*changed)
                cut = payload + sha256(payload).digest()
                path.write_bytes(cut)
                # Keep the enclosing owner binding valid to exercise cut proofs.
                (path.parent / ".owner").write_bytes(
                    checkpoint_module._owner_bytes(saved.checkpoint_id, cut)
                )
                with self.assertRaises(ValueError):
                    self.storage.read_checkpoint("a")
        path.write_bytes(original)
        (path.parent / ".owner").write_bytes(
            checkpoint_module._owner_bytes(saved.checkpoint_id, original)
        )
        self.assertEqual(self.storage.read_checkpoint("a"), saved)
        self.assertEqual([r.sequence for r in self.journal.read_after()], [1, 2, 3, 4])

    def test_invalid_or_truncated_sidecar_never_downgrades_to_legacy(self):
        self.save(2)
        saved = self.storage.read_checkpoint("a")
        path = self.root / "map-files" / saved.checkpoint_id / "map.observation-cut"
        original = path.read_bytes()
        damaged = bytearray(original)
        damaged[20] ^= 1  # Watermark corruption must fail its whole-header checksum.
        for payload in (b"", original[:-1], original + b"extra", bytes(damaged)):
            with self.subTest(size=len(payload)):
                path.write_bytes(payload)
                (path.parent / ".owner").write_bytes(
                    checkpoint_module._owner_bytes(saved.checkpoint_id, payload)
                )
                with self.assertRaises(ValueError):
                    self.storage.read_checkpoint("a")
        path.write_bytes(original)
        (path.parent / ".owner").write_bytes(
            checkpoint_module._owner_bytes(saved.checkpoint_id, original)
        )
        self.assertEqual(self.storage.read_checkpoint("a"), saved)

    def test_sidecar_requires_fixed_member_and_cannot_be_imported_onto_graph_only_group(self):
        self.storage.save("a", self.raster, self.prefix, expected_generation=1)
        saved = self.storage.read_checkpoint("a")
        group = self.root / "map-files" / saved.checkpoint_id
        path = group / "map.observation-cut"
        path.write_bytes(
            storage_module._observation_cut_bytes(
                self.journal.synced_cut(2),
                self.graph.read_bytes(),
                self.scans.read_bytes(),
                self.fixed().payload,
            )
        )
        with self.assertRaises(ValueError):
            self.storage.read_checkpoint("a")

    def test_old_checkpoint_collection_accepts_sidecar_but_preserves_unknown_members(self):
        self.save(1)
        first = self.storage.read_checkpoint("a")
        first_group = self.root / "map-files" / first.checkpoint_id
        self.save(2, expected=first.checkpoint_id)
        self.assertFalse(first_group.exists())
        second = self.storage.read_checkpoint("a")
        second_group = self.root / "map-files" / second.checkpoint_id
        unknown = second_group / "unknown"
        unknown.write_bytes(b"preserve")
        self.save(3, expected=second.checkpoint_id)
        self.assertEqual(unknown.read_bytes(), b"preserve")
        self.assertTrue((second_group / "map.observation-cut").is_file())

    def test_sidecar_symlink_is_never_followed_or_collected(self):
        self.save(1)
        first = self.storage.read_checkpoint("a")
        group = self.root / "map-files" / first.checkpoint_id
        path = group / "map.observation-cut"
        original = path.read_bytes()
        external = self.root / "external"
        external.write_bytes(original)
        path.unlink()
        path.symlink_to(external)
        with self.assertRaises(ValueError):
            self.storage.read_checkpoint("a")
        with self.assertRaises(ValueError):
            self.save(2, expected=first.checkpoint_id)
        self.storage.clear("a", Receipt("clear-link", "clear", 2), expected_generation=1)
        self.assertTrue(path.is_symlink())
        self.assertEqual(external.read_bytes(), original)

    def test_content_generation_change_invalidates_an_existing_sidecar(self):
        self.save(2)
        with self.storage.database.connect(write=True) as db:
            db.execute("UPDATE maps SET generation=generation+1 WHERE id='a'")
        with self.assertRaises(ValueError):
            self.storage.read_checkpoint("a")

    def test_journal_cut_cannot_exceed_successfully_synced_prefix(self):
        with patch(
            "minimal_vehicle.observation_journal.sync_directory", side_effect=OSError("sync")
        ):
            with self.assertRaises(OSError):
                self.journal.append(5, [b"unconfirmed"])
        self.assertEqual(self.journal.synced_cut().watermark, 4)
        for invalid in (5, -1, True, 1 << 64):
            with self.subTest(watermark=invalid), self.assertRaises(ValueError):
                self.journal.synced_cut(invalid)
        self.save(4)
        self.assertEqual(self.storage.read_checkpoint("a").observation_cut.watermark, 4)
        self.journal.collect(4)
        with self.assertRaises(ValueError):
            self.journal.synced_cut(3)

    def test_save_changes_no_schema_and_preserves_uint64_watermark(self):
        with self.storage.database.connect() as db:
            schema = db.execute("SELECT sql FROM sqlite_master WHERE type='table'").fetchall()
        high = (1 << 64) - 1
        self.journal = ObservationJournal(
            self.root, "a", 0, max_bytes=100_000, committed_baseline=high
        )
        self.save(high)
        self.assertEqual(self.storage.read_checkpoint("a").observation_cut.watermark, high)
        with self.storage.database.connect() as db:
            self.assertEqual(
                db.execute("SELECT sql FROM sqlite_master WHERE type='table'").fetchall(), schema
            )


if __name__ == "__main__":
    unittest.main()
