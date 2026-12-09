# Vehicle Data Store Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans for the assigned stage.

**Goal:** Replace the vehicle behind the original deployment entry, use one on-vehicle SQLite database, and support clearing the current map without changing its ID.

**Architecture:** Keep the `minimal_vehicle/` Python package internal. The original real profile in `senior-control/config.json` supplies `database`, `ros_setup`, `cloud_url`, and vehicle settings. One database owns persistent business data, and map generations separate active data from history.

**Tech stack:** SQLite, Python 3.10, ROS 2 Humble, shared Python/TypeScript message contracts, React.

**Spec:** User-approved schema and behavior in the coordinating chat. Required tables are `driving_settings`, `imu_calibrations`, `imu_calibration_jobs`, `maps`, `map_selection`, `map_checkpoints`, `map_operations`, and `schema_migrations`. Every primary key is `id`; `maps.id` keeps existing string IDs, other IDs are integers. `robot_id` is an ordinary field. `map_id` refers only to `maps.id`.

## Global constraints

- Preserve original CLI, service naming, config/data root, credentials and device identity. No public `minimal` naming except internal `minimal_vehicle/`. Use `cloud_url`, not the duplicate `agent_url`; read `ros_setup` rather than hardcoding it. Do not change simulation, Jenkins or Caddy.
- Preserve existing behavior outside the requested changes. No new data-age or motion gating. No unused tables or implementation for tasks, waypoints or Home.
- Store saved driving values as typed versions, successful IMU measurements as independent historical rows, and IMU job outcomes without inventing missing historical data. Latest settings/calibration reads do not erase history. Map IDs, versions, selection generation, raster/graph/fixed bytes and map operation IDs survive import.
- Use `snake_case`, named units, UTC Unix microseconds for wall timestamps, foreign keys, BLOB for binary data and hashes. No generic settings JSON table.
- Compatibility reads only during migration and labeled `//Compatible`. Keep source artifacts and old full-stack `agent.db` intact. Do not modify or restart the actual vehicle during development.

## Review focus

- Imported fixed payload and graph must match, including selected map and idempotency receipts.
- Interrupted imports roll back both data and migration markers, without overwriting source files.
- IMU interrupted/failed jobs do not displace the last successful calibration; repeated job IDs do not resample.
- Docker path translation must point at the same control-root config and DB as deployment validation, not the stale external config.
- Late results from before a clear must never repopulate the new generation; delete remains recoverable soft deletion in storage.

## Stage 1 — Unified schema and storage

- [ ] Add `minimal_vehicle/database.py` and an import module under the same package. Use a shared database path and short transactions; initialize a schema migration marker only in the transaction that completes it. Use SQLite read transactions for the source DB and reuse current validation for typed driving/IMU records. Migrate source datasets transactionally and idempotently; missing sources are not claimed as imported. Keep source unchanged.
- [ ] Update `minimal_vehicle/map_storage.py`, `driving_settings.py`, `imu_calibration.py`, `imu_job_storage.py` and existing direct consumers as needed. Use short write transactions, compare-and-swap driving versions, and preserve shared CLI/worker exclusion without holding a DB write transaction during sampling. Store a legacy saved IMU job's summary if no full measurement can be associated. Keep operation IDs and map selection data. Use soft-delete and generation-aware storage primitives for Stage 3.
- [ ] Verify a real legacy SQLite fixture with saved and empty maps, stock/fixed content, selection, and operation receipts. Verify import once and rollback, driving version persistence, IMU latest/history and job save/failure semantics. Reuse `minimal_vehicle/tests/test_mapping.py`, `test_telemetry_settings.py`, `test_imu_jobs.py`, and IMU CLI/runtime tests. Preserve existing test behavior except retired JSON persistence assumptions.

## Stage 2 — Deploy in place

- [ ] Wire `vehicle_manager/profile.py`, runtime/deployment and original deploy scripts into one real control directory; keep simulation schema independent. Store real runtime config inline, use `cloud_url`, `database`, `ros_setup`, and `lidar_overlay`; omit obsolete keys and no external `vehicle.json` pointer. Keep credential file and private ownership checks. Map Docker control paths correctly and preserve exact old-unit recognition for one-time migration.
- [ ] Document and validate stopped-instance import and rollback under `senior-control`. Keep `agent.db` intact. Do not leave a running external data root or active `minimal`-named service. Validate non-default ROS setup loading, native/Docker deployment planning, install/stop evidence and no accidental legacy/simulation regression using existing deploy tests.

## Stage 3 — Clear and web integration

- [ ] Add `map.clear` using the existing shared request/reply/authorization patterns, regenerate contracts, and connect the mapping controller and existing map management UI. Use the existing map identity and confirm the action. Do not add a new map or expose future restore UX.
- [ ] Clear the active checkpoint and runtime by advancing map generation atomically with the receipt, retaining prior data as history. Build and localize from zero in the new generation. Require generation match for checkpoint commits; stale writers cannot repopulate the current map. Soft-delete hides a map, deselects it in the same transaction if selected, and retains checkpoints/receipts.
- [ ] Verify clear/restart from empty, late old-generation results, soft-delete persistence, duplicate request behavior, and UI real-contract request using existing mapping tests. Review compatibility when deploying cloud relay, vehicle, and web. Run targeted backend, web and deployment checks before PR; live checks are a later step.
