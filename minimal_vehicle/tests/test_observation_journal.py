import errno
import json
import os
import stat
import tempfile
import tracemalloc
import unittest
from contextlib import contextmanager
from hashlib import sha256
from pathlib import Path
from struct import pack_into
from unittest.mock import call, patch

from minimal_vehicle import observation_journal as journal_module


class SimulatedPowerLoss(BaseException):
    pass


class ObservationJournalTests(unittest.TestCase):
    def setUp(self):
        self.module = journal_module
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def journal(self, map_id="map-a", generation=0, **options):
        return self.module.ObservationJournal(
            self.root, map_id, generation, max_bytes=options.pop("max_bytes", 1_000_000), **options
        )

    def records(self, journal, watermark=0):
        return [(record.sequence, record.payload) for record in journal.read_after(watermark)]

    def test_compressed_drain_reopens_alongside_legacy_batch_and_replays_in_order(self):
        from minimal_vehicle.slam_io import _replay_chunks

        journal = self.journal(max_bytes=2_000_000)
        journal.append(1, [b"old"])
        scans = [bytes([n]) * 175_000 for n in range(8)]
        journal.append(2, scans)
        self.assertLess(sum(f.stat().st_size for f in journal.directory.glob("*.batch")), 100_000)
        reopened = self.journal(max_bytes=2_000_000)
        self.assertFalse(reopened.append(2, scans).created)
        chunks = list(_replay_chunks(reopened.replay_batches()))
        self.assertEqual([len(chunk) for chunk in chunks], [1, 5, 3])
        self.assertEqual([r.payload for chunk in chunks for r in chunk], [b"old", *scans])
        self.assertEqual(reopened.collect(6), 1)
        self.assertEqual(self.records(reopened, 6), list(enumerate(scans[5:], 7)))

    def test_restarted_journal_counts_retained_bytes_towards_early_checkpoint(self):
        journal = self.journal(max_bytes=10_000)
        journal.append(1, [b"a" * 3000])
        self.assertFalse(journal.checkpoint_due)
        reopened = self.journal(max_bytes=10_000)
        reopened.append(2, [b"b" * 3000])
        self.assertTrue(reopened.checkpoint_due)

    def test_reanchor_survives_clock_and_odometry_reset_and_reopen(self):
        from minimal_vehicle.stable_checkpoint import RECORD_HEADER, observation_metadata

        def record(n, epoch, stamp, continuation, x):
            meta = json.dumps(
                dict(
                    algorithm_version=1,
                    laser_frame="mv_circle_end_projection",
                    projection_bins=900,
                    source=epoch,
                    circle=n,
                    prediction_source="ekf",
                    prediction_version=1,
                    body_frame="body",
                    sensor_frame="lidar",
                    installation_hex="00",
                    evidence_epoch_id=epoch,
                    continuation=continuation,
                    source_stamp_ns=stamp,
                    sampled_steady_ns=stamp,
                    raw_odom=[x, 0.0, 0.0],
                )
            ).encode()
            raw = RECORD_HEADER.pack(b"MVOBSRC\0", 3, n, len(meta), 1, 1, 1) + meta + b"xyz"
            return raw + sha256(raw).digest()

        old = record(1, "old", 9000, {}, 4.0)
        anchor = dict(
            id="f" * 32,
            through=1,
            parent=sha256(old).hexdigest(),
            previous="",
            stamp_ns=42,
            pose=[8.0, 6.0, 3.1],
            frames=3,
            evidence_sha256="e" * 64,
        )
        moved = record(2, anchor["id"], 50, dict(reanchor=anchor), 0.0)
        log = self.journal()
        log.append(1, [old])
        log.append(2, [moved])
        recovered = self.journal()
        previous, new = (batch[0] for batch in recovered.replay_batches())
        meta = observation_metadata(new.payload, 2)
        self.assertEqual(
            meta["continuation"]["reanchor"]["parent"], sha256(previous.payload).hexdigest()
        )
        self.assertEqual(meta["raw_odom"], [0.0, 0.0, 0.0])
        self.assertEqual(meta["sampled_steady_ns"], 50)
        for bad in (
            dict(frames=2),
            dict(through=2),
            dict(stamp_ns=51),
            dict(witness_sha256="a" * 64),
        ):
            with self.assertRaises(ValueError):
                observation_metadata(record(2, anchor["id"], 50, dict(reanchor=anchor | bad), 0), 2)

    def test_normal_append_has_constant_syncs_and_no_historical_body_reads(self):
        journal = self.journal()
        real_regular = self.module._regular_file
        body_reads = []

        class ObservedFile:
            def __init__(self, stream, path):
                self.stream, self.path = stream, path

            def __getattr__(self, name):
                return getattr(self.stream, name)

            def read(self, size=-1):
                if self.path.suffix == ".batch" and size > self.module_header:
                    body_reads.append(self.path.name)
                return self.stream.read(size)

            module_header = self.module._HEADER_SIZE

        @contextmanager
        def observed(path):
            with real_regular(path) as stream:
                yield ObservedFile(stream, path)

        sync_counts = []
        with patch.object(self.module, "_regular_file", side_effect=observed):
            for sequence in range(1, 7):
                with patch.object(os, "fsync", wraps=os.fsync) as synced:
                    journal.append(sequence, [b"x" * 256])
                sync_counts.append(synced.call_count)
        self.assertEqual(sync_counts, [2] * 6, (sync_counts, body_reads))
        self.assertEqual(body_reads, [])
        with (
            patch.object(self.module, "_regular_file", side_effect=observed),
            patch.object(os, "fsync", wraps=os.fsync) as synced,
        ):
            self.assertFalse(journal.append(3, [b"x" * 256]).created)
        self.assertEqual(len(body_reads), 1)
        self.assertEqual(synced.call_count, 2)
        body_reads.clear()
        with patch.object(self.module, "_regular_file", side_effect=observed):
            self.journal()
        self.assertEqual(len(body_reads), 6)  # Reopen still validates every body.

    def test_empty_generation_without_owner_can_finish_initialization(self):
        journal = self.journal()
        (journal.directory / ".owner").unlink()
        recovered = self.journal()
        recovered.append(1, [b"after empty initialization"])
        self.assertEqual(self.records(self.journal()), [(1, b"after empty initialization")])

    def test_same_owner_uncertain_retry_checks_only_its_target_batch(self):
        for publish in (False, True):
            with self.subTest(publish=publish):
                journal = self.journal(f"uncertain-{publish}")
                for sequence in range(1, 6):
                    journal.append(sequence, [b"old" * 100])
                real_link = os.link

                def interrupted_link(
                    source, target, publish=publish, real_link=real_link, **options
                ):
                    if publish:
                        real_link(source, target, **options)
                    raise SimulatedPowerLoss()

                with patch.object(os, "link", side_effect=interrupted_link):
                    with self.assertRaises(SimulatedPowerLoss):
                        journal.append(6, [b"new"])
                self.assertEqual(journal.committed_through, 5)
                with (
                    patch.object(journal, "_read_batch", wraps=journal._read_batch) as reads,
                    patch.object(os, "fsync", wraps=os.fsync) as synced,
                ):
                    receipt = journal.append(6, [b"new"])
                self.assertEqual(receipt.created, not publish)
                self.assertEqual(synced.call_count, 2)
                self.assertEqual(reads.call_count, int(publish))
                if publish:
                    self.assertEqual(reads.call_args.args[1:], (6, 6))
                self.assertEqual(journal.committed_through, 6)
                self.assertEqual(len(self.records(self.journal(f"uncertain-{publish}"))), 6)

    def test_interrupted_owner_stage_leaves_empty_generation_and_is_retained(self):
        for complete in (False, True):
            with self.subTest(complete=complete), tempfile.TemporaryDirectory() as name:
                root = Path(name)
                real_write = self.module._write_synced

                def interrupted_write(stream, content, complete=complete, real_write=real_write):
                    if complete:
                        real_write(stream, content)
                    else:
                        stream.write(content[:7])
                        stream.flush()
                        os.fsync(stream.fileno())
                    raise SimulatedPowerLoss()

                with patch.object(self.module, "_write_synced", side_effect=interrupted_write):
                    with self.assertRaises(SimulatedPowerLoss):
                        self.module.ObservationJournal(root, "map-a", 0, max_bytes=1000)
                parent = root / "observation-journal"
                stages = list(parent.glob(".owner-*"))
                self.assertEqual(len(stages), 1)
                saved = stages[0].read_bytes()
                generation = next(path for path in parent.iterdir() if path.is_dir())
                self.assertEqual(list(generation.iterdir()), [])
                recovered = self.module.ObservationJournal(root, "map-a", 0, max_bytes=1000)
                recovered.append(1, [b"recover"])
                self.assertEqual(self.records(recovered), [(1, b"recover")])
                recovered.collect(1)
                self.assertEqual(stages[0].read_bytes(), saved)
                used = (generation / ".owner").stat().st_size + stages[0].stat().st_size
                limited = self.module.ObservationJournal(
                    root, "map-a", 0, max_bytes=used, committed_baseline=1
                )
                with self.assertRaises(self.module.JournalCapacityError):
                    limited.append(2, [b"budget includes owner orphan"])

    def test_owner_publication_interruption_reopens_valid_marker(self):
        real_link = os.link

        def publish_then_stop(source, destination, **options):
            real_link(source, destination, **options)
            raise SimulatedPowerLoss()

        with patch.object(os, "link", side_effect=publish_then_stop):
            with self.assertRaises(SimulatedPowerLoss):
                self.journal()
        recovered = self.journal()
        stages = list(recovered.directory.parent.glob(".owner-*"))
        self.assertEqual(len(stages), 1)
        self.assertEqual(stages[0].read_bytes(), (recovered.directory / ".owner").read_bytes())
        recovered.append(1, [b"published owner"])
        self.assertEqual(self.records(recovered), [(1, b"published owner")])

    def test_ownerless_nonempty_generation_and_partial_owner_are_never_adopted(self):
        journal = self.journal()
        owner = journal.directory / ".owner"
        owner.unlink()
        unknown = journal.directory / "unknown"
        unknown.write_bytes(b"do not adopt")
        with self.assertRaises(self.module.JournalCorruption):
            self.journal()
        self.assertEqual(unknown.read_bytes(), b"do not adopt")
        unknown.unlink()
        owner.write_bytes(b"minimal-")
        with self.assertRaises(self.module.JournalCorruption):
            self.journal()
        self.assertEqual(owner.read_bytes(), b"minimal-")

    def test_unknown_owner_stage_is_neither_followed_nor_deleted(self):
        journal = self.journal()
        (journal.directory / ".owner").unlink()
        external = self.root / "external"
        external.write_bytes(b"external source")
        stage = journal.directory.parent / f".owner-{journal.directory.name}-unknown"
        stage.symlink_to(external)
        recovered = self.journal()
        recovered.append(1, [b"new"])
        recovered.collect(1)
        self.assertTrue(stage.is_symlink())
        self.assertEqual(external.read_bytes(), b"external source")

    def test_initial_directory_sync_failure_is_confirmed_on_retry(self):
        with patch.object(self.module, "sync_directory", side_effect=OSError(errno.EIO, "sync")):
            with self.assertRaises(OSError):
                self.journal()
        self.assertTrue((self.root / "observation-journal").is_dir())
        with patch.object(
            self.module, "sync_directory", wraps=self.module.sync_directory
        ) as synced:
            recovered = self.journal()
        self.assertIn(call(self.root.resolve()), synced.call_args_list)
        recovered.append(1, [b"after retry"])
        self.assertEqual(self.records(self.journal()), [(1, b"after retry")])

    def test_no_baseline_recovers_opaque_records_from_sequence_one(self):
        journal = self.journal()
        self.assertEqual(journal.committed_through, 0)
        receipt = journal.append(1, [b"\x00\xffopaque", b"", b"not SDK fields"])
        self.assertEqual(
            (receipt.first_sequence, receipt.last_sequence, receipt.created), (1, 3, True)
        )
        reopened = self.journal()
        self.assertEqual(reopened.committed_through, 3)
        self.assertEqual(
            self.records(reopened), [(1, b"\x00\xffopaque"), (2, b""), (3, b"not SDK fields")]
        )

    def test_exact_retry_does_not_duplicate_or_replace_immutable_batch(self):
        journal = self.journal()
        journal.append(1, [b"one", b"two"])
        batch = next(journal.directory.glob("*.batch"))
        before = (batch.stat().st_ino, batch.read_bytes())
        receipt = journal.append(1, [b"one", b"two"])
        self.assertFalse(receipt.created)
        with self.assertRaises(self.module.JournalConflict):
            journal.append(1, [b"changed", b"two"])
        self.assertEqual((batch.stat().st_ino, batch.read_bytes()), before)
        self.assertEqual(self.records(self.journal()), [(1, b"one"), (2, b"two")])

    def test_committed_baseline_skips_prefix_without_deleting_crossing_batch(self):
        journal = self.journal()
        journal.append(1, [b"one", b"two", b"three"])
        journal.append(4, [b"four"])
        recovered = self.journal(committed_baseline=2)
        self.assertEqual(self.records(recovered, 2), [(3, b"three"), (4, b"four")])
        self.assertEqual(recovered.collect(2), 0)
        self.assertEqual(len(list(recovered.directory.glob("*.batch"))), 2)
        # The upper pointer can be committed before journal collection runs.
        recovered = self.journal(committed_baseline=3)
        self.assertEqual(self.records(recovered, 3), [(4, b"four")])
        self.assertEqual(recovered.collect(3), 1)
        recovered = self.journal(committed_baseline=3)
        recovered.append(5, [b"five"])
        self.assertEqual(self.records(recovered, 3), [(4, b"four"), (5, b"five")])

    def test_map_and_content_generations_have_independent_sequence_spaces(self):
        journals = [
            self.journal("../map-a", 0),
            self.journal("../map-a", 1),
            self.journal("map-b", 0),
        ]
        for index, journal in enumerate(journals):
            journal.append(1, [bytes([index])])
        self.assertEqual(len({journal.directory for journal in journals}), 3)
        self.assertEqual(
            [self.records(journal) for journal in journals],
            [[(1, b"\x00")], [(1, b"\x01")], [(1, b"\x02")]],
        )
        journals[0].collect(1)
        self.assertEqual(self.records(journals[1]), [(1, b"\x01")])

    def test_missing_middle_batch_is_not_treated_as_uncommitted_tail(self):
        journal = self.journal()
        for sequence in (1, 2, 3):
            journal.append(sequence, [bytes([sequence])])
        batches = sorted(journal.directory.glob("*.batch"))
        batches[1].unlink()
        with self.assertRaises(self.module.JournalCorruption):
            self.journal()

    def test_new_append_rejects_sequence_gaps_and_partial_overlap(self):
        journal = self.journal()
        journal.append(1, [b"one", b"two"])
        for first, payloads in ((4, [b"gap"]), (2, [b"two", b"three"]), (1, [b"one"])):
            with self.subTest(first=first, payloads=payloads):
                with self.assertRaises(self.module.JournalConflict):
                    journal.append(first, payloads)
        self.assertEqual(self.records(journal), [(1, b"one"), (2, b"two")])

    def test_fully_synced_but_unpublished_tail_is_not_recovered_or_collected(self):
        journal = self.journal()
        journal.append(1, [b"old"])
        # Termination after real file fsync, before the atomic publication call.
        with patch.object(self.module.os, "link", side_effect=SimulatedPowerLoss):
            with self.assertRaises(SimulatedPowerLoss):
                journal.append(2, [b"unpublished"])
        pending = list(journal.directory.glob(".pending-*"))
        self.assertEqual(len(pending), 1)
        saved_tail = pending[0].read_bytes()
        self.assertIn(b"unpublished", saved_tail)
        self.assertEqual(journal.committed_through, 1)
        recovered = self.journal()
        self.assertEqual(self.records(recovered), [(1, b"old")])
        recovered.append(2, [b"unpublished"])
        self.assertEqual(self.records(recovered), [(1, b"old"), (2, b"unpublished")])
        recovered.collect(2)
        self.assertEqual(pending[0].read_bytes(), saved_tail)

    def test_file_sync_failure_preserves_prior_batch_and_confirmed_watermark(self):
        journal = self.journal()
        journal.append(1, [b"old"])
        prior = {path.name: path.read_bytes() for path in journal.directory.glob("*.batch")}
        real_sync = os.fsync

        def disk_full_on_large_staged_file(descriptor):
            info = os.fstat(descriptor)
            if stat.S_ISREG(info.st_mode) and info.st_size > 1000:
                raise OSError(errno.ENOSPC, "injected disk full")
            real_sync(descriptor)

        with patch.object(self.module.os, "fsync", side_effect=disk_full_on_large_staged_file):
            with self.assertRaises(OSError):
                journal.append(2, [b"x" * 2048])
        self.assertEqual(journal.committed_through, 1)
        self.assertEqual({p.name: p.read_bytes() for p in journal.directory.glob("*.batch")}, prior)
        self.assertEqual(self.records(self.journal()), [(1, b"old")])
        self.assertEqual(list(journal.directory.glob(".pending-*")), [])

    def test_directory_sync_failure_is_unconfirmed_until_successful_recovery(self):
        journal = self.journal()
        journal.append(1, [b"old"])
        real_sync = self.module.sync_directory
        calls = 0

        def fail_after_publication(path):
            nonlocal calls
            calls += 1
            if calls >= 1:
                raise OSError(errno.EIO, "injected directory sync failure")
            real_sync(path)

        with patch.object(self.module, "sync_directory", side_effect=fail_after_publication):
            with self.assertRaises(OSError):
                journal.append(2, [b"new"])
            self.assertEqual(journal.committed_through, 1)
            self.assertEqual(len(list(journal.directory.glob("*.batch"))), 2)
            with self.assertRaises(OSError):
                journal.read_after(0)
            self.assertEqual(journal.committed_through, 1)
        recovered = self.journal()
        self.assertEqual(recovered.committed_through, 2)
        self.assertFalse(recovered.append(2, [b"new"]).created)
        self.assertEqual(self.records(recovered), [(1, b"old"), (2, b"new")])

    def test_atomic_publication_does_not_overwrite_a_racing_destination(self):
        journal = self.journal()
        journal.append(1, [b"old"])
        real_link = os.link
        blocked = None

        def occupied_destination(source, target, **options):
            nonlocal blocked
            blocked = Path(target)
            blocked.write_bytes(b"foreign data")
            return real_link(source, target, **options)

        with patch.object(self.module.os, "link", side_effect=occupied_destination):
            with self.assertRaises(FileExistsError):
                journal.append(2, [b"new"])
        self.assertEqual(blocked.read_bytes(), b"foreign data")
        self.assertEqual(journal.committed_through, 1)
        with self.assertRaises(self.module.JournalCorruption):
            self.journal()

    def test_data_sync_precedes_publication_and_directory_sync_precedes_confirmation(self):
        journal = self.journal()
        synced_inodes = set()
        events = []
        real_sync = os.fsync
        real_link = os.link
        real_directory_sync = self.module.sync_directory

        def sync_file(descriptor):
            real_sync(descriptor)
            info = os.fstat(descriptor)
            if stat.S_ISREG(info.st_mode):
                synced_inodes.add((info.st_dev, info.st_ino))

        def publish(source, target, **options):
            info = Path(source).lstat()
            self.assertIn((info.st_dev, info.st_ino), synced_inodes)
            real_link(source, target, **options)
            events.append("published complete synced inode")

        def sync_directory(path):
            real_directory_sync(path)
            if list(journal.directory.glob("*.batch")):
                self.assertEqual(journal.committed_through, 0)
                events.append("directory synchronized before confirmation")

        with (
            patch.object(self.module.os, "fsync", side_effect=sync_file),
            patch.object(self.module.os, "link", side_effect=publish),
            patch.object(self.module, "sync_directory", side_effect=sync_directory),
        ):
            journal.append(1, [b"bytes on real disk"])
        self.assertEqual(
            events,
            ["published complete synced inode", "directory synchronized before confirmation"],
        )
        self.assertEqual(journal.committed_through, 1)
        self.assertEqual(self.records(self.journal()), [(1, b"bytes on real disk")])

    def test_collection_interruption_can_reopen_at_already_committed_baseline(self):
        journal = self.journal()
        for sequence in (1, 2, 3):
            journal.append(sequence, [bytes([sequence])])
        first, second, third = sorted(journal.directory.glob("*.batch"))
        original_unlink = Path.unlink

        def fail_second(path, *args, **options):
            if path == second:
                raise OSError(errno.EIO, "injected cleanup interruption")
            return original_unlink(path, *args, **options)

        with patch.object(Path, "unlink", autospec=True, side_effect=fail_second):
            with self.assertRaises(OSError):
                journal.collect(2)
        self.assertFalse(first.exists())
        self.assertTrue(second.exists())
        self.assertTrue(third.exists())
        recovered = self.journal(committed_baseline=2)
        self.assertEqual(self.records(recovered, 2), [(3, b"\x03")])
        self.assertEqual(recovered.collect(2), 1)
        self.assertEqual(self.records(recovered, 2), [(3, b"\x03")])

    def test_corrupt_or_truncated_published_tail_is_never_silently_skipped(self):
        journal = self.journal()
        journal.append(1, [b"one"])
        journal.append(2, [b"two"])
        path = sorted(journal.directory.glob("*.batch"))[-1]
        original = path.read_bytes()
        for content in (original[:40], original[:-1], original[:-1] + b"!", original + b"!"):
            with self.subTest(length=len(content)):
                path.write_bytes(content)
                with self.assertRaises(self.module.JournalCorruption):
                    journal.read_after(0)
                path.write_bytes(original)

    def test_checksum_valid_invalid_metadata_and_record_lengths_are_rejected(self):
        journal = self.journal()
        journal.append(1, [b"one"])
        path = next(journal.directory.glob("*.batch"))
        original = path.read_bytes()
        # Published v1 fields: version at 8, first/last/count/length at 44/52/60/68;
        # digest at 76; the first opaque record length starts at 108.
        changes = ((8, "<I", 2), (44, "<Q", 2), (60, "<Q", 2), (68, "<Q", 12), (108, "<Q", 100))
        for offset, format_, value in changes:
            with self.subTest(offset=offset):
                changed = bytearray(original)
                pack_into(format_, changed, offset, value)
                changed[76:108] = sha256(changed[:76] + changed[108:]).digest()
                path.write_bytes(changed)
                with self.assertRaises(self.module.JournalCorruption):
                    self.journal()
                path.write_bytes(original)

    def test_batch_copied_from_another_generation_is_rejected(self):
        source = self.journal(generation=0)
        source.append(1, [b"old-generation"])
        target = self.journal(generation=1)
        original = next(source.directory.glob("*.batch"))
        (target.directory / original.name).write_bytes(original.read_bytes())
        with self.assertRaises(self.module.JournalCorruption):
            target.read_after(0)
        self.assertEqual(target.committed_through, 0)

    def test_checksum_valid_overlapping_batch_is_rejected(self):
        journal = self.journal()
        journal.append(1, [b"one", b"two"])
        journal.append(3, [b"three"])
        original = sorted(journal.directory.glob("*.batch"))[-1]
        changed = bytearray(original.read_bytes())
        pack_into("<QQ", changed, 44, 2, 2)
        changed[76:108] = sha256(changed[:76] + changed[108:]).digest()
        original.unlink()
        (journal.directory / "00000000000000000002-00000000000000000002.batch").write_bytes(changed)
        with self.assertRaises(self.module.JournalCorruption):
            self.journal()

    def test_checksum_valid_trailing_record_data_is_rejected(self):
        journal = self.journal()
        journal.append(1, [b"one"])
        path = next(journal.directory.glob("*.batch"))
        changed = bytearray(path.read_bytes() + b"unclaimed")
        pack_into("<Q", changed, 68, len(changed) - 108)
        changed[76:108] = sha256(changed[:76] + changed[108:]).digest()
        path.write_bytes(changed)
        with self.assertRaises(self.module.JournalCorruption):
            self.journal()

    def test_capacity_failure_and_exact_retry_preserve_existing_bytes(self):
        journal = self.journal()
        journal.append(1, [b"old"])
        before = {p.name: p.read_bytes() for p in journal.directory.iterdir()}
        used = sum(p.lstat().st_size for p in journal.directory.iterdir())
        limited = self.journal(max_bytes=used)
        with self.assertRaises(self.module.JournalCapacityError):
            limited.append(2, [b"new"])
        self.assertEqual(limited.committed_through, 1)
        self.assertFalse(limited.append(1, [b"old"]).created)
        self.assertEqual({p.name: p.read_bytes() for p in journal.directory.iterdir()}, before)
        self.assertEqual(self.records(self.journal(max_bytes=used)), [(1, b"old")])

    def test_oversized_batch_is_rejected_before_allocating_an_encoded_payload_copy(self):
        journal = self.journal(max_bytes=1024)
        payload = b"x" * (2 * 1024 * 1024)
        tracemalloc.start()
        try:
            with self.assertRaises(self.module.JournalCapacityError):
                journal.append(1, [payload])
            _, peak = tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()
        self.assertLess(peak, 512 * 1024)
        self.assertEqual(journal.committed_through, 0)
        self.assertEqual(self.records(journal), [])

    def test_budget_accounts_for_pending_and_unknown_entries_without_deleting_them(self):
        journal = self.journal()
        journal.append(1, [b"old"])
        unknown = journal.directory / "user-notes"
        unknown.write_bytes(b"keep" * 200)
        pending = journal.directory / (".pending-" + "f" * 32)
        pending.write_bytes(b"uncommitted bytes")
        used = sum(p.lstat().st_size for p in journal.directory.iterdir())
        limited = self.journal(max_bytes=used)
        with self.assertRaises(self.module.JournalCapacityError):
            limited.append(2, [b"new"])
        limited.collect(1)
        self.assertEqual(unknown.read_bytes(), b"keep" * 200)
        self.assertEqual(pending.read_bytes(), b"uncommitted bytes")

    def test_collection_requires_nondecreasing_known_baseline_and_keeps_unknown_symlink(self):
        journal = self.journal()
        journal.append(1, [b"old"])
        external = self.root / "outside-owned-log"
        external.write_bytes(b"keep")
        unknown = journal.directory / "unknown-link"
        unknown.symlink_to(external)
        for watermark in (-1, 2, True):
            with self.subTest(watermark=watermark):
                with self.assertRaises(ValueError):
                    journal.collect(watermark)
        self.assertEqual(journal.collect(1), 1)
        self.assertTrue(unknown.is_symlink())
        self.assertEqual(external.read_bytes(), b"keep")
        with self.assertRaises(ValueError):
            journal.collect(0)
        with self.assertRaises(self.module.JournalConflict):
            journal.append(1, [b"cannot verify collected payload"])
        self.assertEqual(self.records(self.journal(committed_baseline=1), 1), [])

    def test_recognized_batch_symlink_blocks_read_and_collection_without_following(self):
        journal = self.journal()
        journal.append(1, [b"old"])
        batch = next(journal.directory.glob("*.batch"))
        content = batch.read_bytes()
        external = self.root / "not-owned-by-journal"
        batch.rename(external)
        batch.symlink_to(external)
        with self.assertRaises(self.module.JournalCorruption):
            journal.collect(1)
        with self.assertRaises(self.module.JournalCorruption):
            self.journal()
        self.assertTrue(batch.is_symlink())
        self.assertEqual(external.read_bytes(), content)

    def test_changed_owner_or_nonprivate_directory_is_not_adopted(self):
        journal = self.journal()
        journal.append(1, [b"old"])
        owner = journal.directory / ".owner"
        saved_owner = owner.read_bytes()
        owner.write_bytes(b"someone else")
        with self.assertRaises(self.module.JournalCorruption):
            self.journal()
        owner.write_bytes(saved_owner)
        journal.directory.chmod(0o755)
        with self.assertRaises(self.module.JournalCorruption):
            self.journal()
        journal.directory.chmod(0o700)
        self.assertEqual(self.records(self.journal()), [(1, b"old")])

    def test_uint64_last_sequence_does_not_wrap_or_restart_at_one(self):
        maximum = (1 << 64) - 1
        journal = self.journal(committed_baseline=maximum - 1)
        journal.append(maximum, [b"last"])
        self.assertEqual(self.records(journal, maximum - 1), [(maximum, b"last")])
        self.assertFalse(journal.append(maximum, [b"last"]).created)
        for first, values in ((maximum + 1, [b"overflow"]), (maximum, [b"one", b"overflow"])):
            with self.assertRaises(ValueError):
                journal.append(first, values)
        self.assertEqual(journal.committed_through, maximum)
        journal.collect(maximum)
        self.assertEqual(self.records(self.journal(committed_baseline=maximum), maximum), [])

    def test_invalid_records_and_numeric_arguments_do_not_create_batches(self):
        journal = self.journal()
        invalid_batches = (
            (0, [b"zero"]),
            (True, [b"bool"]),
            (1, []),
            (1, ["text"]),
            (1, [bytearray(b"mutable")]),
        )
        for first, values in invalid_batches:
            with self.subTest(first=first, values=values):
                with self.assertRaises(ValueError):
                    journal.append(first, values)
        invalid_options = (
            {"generation": -1},
            {"generation": True},
            {"committed_baseline": -1},
            {"max_bytes": True},
            {"max_bytes": 0},
        )
        for options in invalid_options:
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    self.journal(**options)
        self.assertEqual(self.records(journal), [])
        self.assertEqual(list(journal.directory.glob("*.batch")), [])


if __name__ == "__main__":
    unittest.main()
