# Map Checkpoint Files Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans for the assigned stages. Steps use checkboxes.

**Goal:** Retire `map_checkpoints`, discard its existing large payloads, and rebuild selected maps into file-backed checkpoints.

**Architecture:** The existing `maps` catalog stores only relative file references and small checkpoint metadata. The SLAM files live below the private control root, and a single catalog transaction publishes an intact pair. A separate offline rebuild copies only the allowed lightweight tables from the old DB.

**Tech stack:** Python 3.10, SQLite, POSIX files, ROS 2 Humble `slam_toolbox`.

**Spec:** User requested paths directly in `maps`, no replacement checkpoint table, no import/export of existing checkpoint payloads, and rebuilding from empty. Keep map identity, selection and soft-deletion records, operation receipts, settings, IMU and pairing. Web and deployment entry remain unchanged.

## Global constraints

- Use existing `senior-control` data root. Keep active/current map metadata and two relative paths directly on `maps`, no large raster/posegraph/scan/fixed bytes in SQLite. Use associated native sidecar files with existing proof/format validation.
- Preserve map/selection generation fencing, operation idempotence and clean restart on clear. An automatic save retains only the latest complete pair. Soft deletion retains the catalog row and last current file group. Never import an old checkpoint or discard unrelated user data.
- Real vehicle actions are separate. Never stop, delete, overwrite or open the live DB writable during development. Do not bypass SQLite hot-journal recovery. `DROP` alone does not reclaim space on the filesystem. Do not use a 4 GB full backup or VACUUM of the original.

## Review focus

- Path proof stays under a private control root. A partial write, stale generation, or native proof mismatch cannot publish a half-pair.
- Keep current one until a complete on-disk pair is installed and SQLite commit succeeds; only then remove its old version. Unknown paths are never targets of cleanup.
- User-authorized reset copies and compares non-map payloads, not checkpoint BLOBs. Source and destination remain independent until explicit cutover.

## Stage 1 — Schema and runtime storage

- [ ] Update `minimal_vehicle/database.py` to recognize only the new schema at runtime. Add regular checkpoint metadata and relative file paths to `maps`; omit `map_checkpoints` entirely.
- [ ] Update `minimal_vehicle/map_storage.py` and direct Mapping/SLAM consumers. Use a same-filesystem staging directory, validate and publish the complete group, then update `maps` under the existing selection fence. Do not alter the old reference until the transaction commits. Recover/purge only owned unreferenced transient directories. Do not change SLAM wire format.
- [ ] Update `minimal_vehicle/data_import.py` to preserve legacy map identity, selection and operation metadata without reading previous map payloads. Normal launch does not silently migrate old `vehicle.db`.
- [ ] Verify repeated stock/fixed saves do not accumulate current checkpoints, failed/stale saves preserve previous paired files, and clear/restart starts empty without old-session writeback. Reuse existing checkpoint/clear tests and actual isolated Humble scenario where available.

## Stage 2 — Offline rebuild and cutover operations

- [ ] Add a narrowly scoped offline rebuild module or tool. Read an already recovered stopped legacy database, copy the explicit lightweight table columns with foreign keys, strip all old map payloads, advance selection/map generations, reject unknown schema and ensure useful integrity checks. Create a small separate destination without altering the source or executing deployment commands.
- [ ] Verify a legacy source containing BLOBs, multiple maps and IMU/setting rows preserves every intended lightweight field and keeps the source intact. Prove the importer never selects dropped checkpoint payloads and cannot overwrite the input or an existing output.
- [ ] Update the existing vehicle deployment manual for obtaining space, stopping owners and recovering the hot journal normally, verifying loss-boundary and same-volume replacement, clearing the old inode only after validation, and checking map/IMU/settings after start. No hidden runtime migration or new deploy command.
