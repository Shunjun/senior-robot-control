# Stage 2 delivery / execution ledger

Plan: `docs/superpowers/plans/2026-12-09-vehicle-data-store.md`, Stage 2 only.
Branch/HEAD remain `feat/vehicle-data-store` / `eee638ba`. Delivery is uncommitted.
The pre-existing Stage 1 dirty files and untracked schema/import implementation were retained.
No network, SSH, real vehicle deployment, development server, commit or push was performed.

## Files changed by this stage

| Files | Change |
| --- | --- |
| `senior_control/src/vehicle_manager/profile.py` | Inline real vehicle fields, default vehicle.db, control-root DB validation, simulation paths retained; historical read delegated to upgrade module |
| `senior_control/src/vehicle_manager/minimal_runtime.py` → `vehicle_runtime.py` | Rename; inline validation, configured ros_setup, single writable root, old external supervisor shutdown evidence, read-only preflight without pycache writes |
| `senior_control/src/vehicle_manager/deployment_upgrade.py` (new) | One-time old config read, exact historical unit recognition, asset boundary validation, clean config serialization and disposable SQLite import |
| `senior_control/src/vehicle_manager/deployment.py` | Shared runtime root mapping, original hashed service, config/DB/artifact install and rollback, absolute DB path normalization |
| `senior_control/src/vehicle_manager/cli.py` | Use renamed runtime in original lifecycle |
| `senior_control/src/vehicle_manager/operator_actions.py` | Same mapped runtime; config/DB inode receipts and fenced Docker rollback |
| `deploy/vehicle-runtime.sh` | Explicit formal control/config.json and device.json, specified ROS setup, control-local tmp/logs, no positional old runtime entry; discard retired caller token |
| `deploy/vehicle-supervise.py` | Formal config default, public runtime token/child label renamed, preserve original process-group stop logic |
| `deploy/vehicle-stop.sh` | Versioned Python/control-root stop entry; remove old static fallback |
| `deploy/senior-vehicle.service` | Current-name reference only; original CLI generates the real hashed unit |
| `bin/senior-robot.sh` | Mark retired static owner recognition as //Compatible; original command routing retained |
| `minimal_vehicle/agent.py` | Layered on Stage 1 changes: cloud_url/new token input, inline mapping scratch default, formal real startup does not import old JSON/maps |
| `minimal_vehicle/imu_calibrate.py` | Layered on Stage 1 changes: formal real config has no legacy profile import source; retain standalone historical import API |
| `minimal_vehicle/pyproject.toml` | Public distribution/console scripts use senior-vehicle; Python source package remains minimal_vehicle |
| `config/vehicle-real.example.json`, `config/agent.example.json` | Inline real example; database/ros_setup/lidar_overlay; Docker example retains container selection; no obsolete keys or retired data-root paths |
| `senior_control/tests/test_control_directory_cli.py` | Real inline fixtures, migration data/evidence/rollback/redeploy cases, Docker DB/config mapping, absolute-path normalization, formal IMU no startup import |
| `tests/deploy/test_minimal_vehicle_runtime.py` | Same-root real shell fixtures, explicit non-default setup, temp/log and secret isolation; resolve helper shebang for checkout paths containing spaces |
| `minimal_vehicle/README.md`, `deploy/vehicle-deploy.md`, `docs/operations/vehicle-deploy.md` | Current deployment/data contract, stopped migration, asset relocation limits, rollback and field documentation |
| This file | Evidence and boundaries |

No Stage 1 schema/import/storage implementation was rewritten. In particular this stage did not
edit database.py, data_import.py, map_storage.py, mapping.py or the Stage 1 test files.
No Stage 3 map.clear, simulation/Jenkins/Caddy change, new deploy command or control gating was added.

## Evidence

Initial RED: the updated inline/default DB and native/Docker plan tests failed 3/3 against the old
profile schema. GREEN: those expectations now pass in the final suite. An additional absolute DB
normalization regression was observed RED, then GREEN after config joined the deploy transaction.

Final core command (Python 3.10.22, existing parent checkout environment):

```sh
'/Users/zhangshunjun/Wheel 机器人/senior-robot-control/.venv/bin/python' -m pytest senior_control/tests/test_control_directory_cli.py tests/deploy/test_minimal_vehicle_runtime.py senior_control/tests/test_shell_cli.py senior_control/tests/test_vehicle_cli.py -q
```

**113 passed in 30.58s**, log `/private/tmp/vehicle-stage2-final-core.log`.
This includes the three requested deployment suites and original CLI/simulation regression.
Real host effects are faked; runtime tests use real isolated local process groups with fake ROS
and Agent executables. The explicit temporary setup.bash is sourced by the real Bash wrapper,
with underlay/vendor import provenance asserted. The check-only path loads proposed mapping
dependencies even before migration replaces the old config, without starting children.

Additional storage regression command, using an already available dependency environment
(Python 3.14.4; no installation/download):

```sh
PYTHONPATH=contracts/src:senior_control/src:minimal_vehicle/tests /private/tmp/imu-web-test-venv/bin/python -m pytest senior_control/tests/test_control_directory_cli.py senior_control/tests/test_vehicle_cli.py minimal_vehicle/tests/test_database.py minimal_vehicle/tests/test_imu_calibration.py minimal_vehicle/tests/test_imu_jobs.py minimal_vehicle/tests/test_mapping.py minimal_vehicle/tests/test_telemetry_settings.py -k 'not agent_confirms_immediately and not agent_heartbeat_and_manual and not agent_relays_settings' -q
```

**123 passed, 1 skipped, 3 deselected**, log `/private/tmp/vehicle-stage2-regression.log`.
That run preceded the final added formal-IMU-startup test, which passed in the final 113-test core run.
The skipped test requires real Humble. The three deselected transport tests bind localhost;
an earlier sandbox run failed only those binds with PermissionError. They were not retried outside
the sandbox, respecting this task's no-network scope. The parent Python 3.10 environment lacks
websockets, so it was used for deployment tests rather than those extra storage/transport tests.

Final static commands:

```sh
'/Users/zhangshunjun/Wheel 机器人/senior-robot-control/.venv/bin/ruff' check senior_control/src/vehicle_manager/{profile.py,vehicle_runtime.py,deployment.py,deployment_upgrade.py,cli.py,operator_actions.py} minimal_vehicle/agent.py minimal_vehicle/imu_calibrate.py deploy/vehicle-supervise.py tests/deploy/test_minimal_vehicle_runtime.py senior_control/tests/test_control_directory_cli.py
bash -n deploy/vehicle-runtime.sh deploy/vehicle-stop.sh bin/senior-robot.sh
git diff --check
```

All passed. The macOS sandbox denies ps/PTY queries, so the final core run was allowed those OS
calls outside the sandbox. One earlier orphan-group run failed to produce its stopped receipt;
the standalone reproduction and final full core run passed. No process-group logic was weakened
to make this pass; this remains local process evidence, not Linux/hardware proof.

## Migration cases checked

- A real legacy SQLite catalog with selected saved map, posegraph/scan bytes and operation receipt,
  driving version 11, successful IMU measurement and saved job summary imports through Stage 1.
  Original vehicle JSON, SQLite, Driving/IMU JSON, old agent.db and device.json remain unchanged.
- The actual previous external-config unit shape and old combined unit shape are matched exactly;
  a modified unit/environment/link, missing cleanup ledger, stale/missing stop receipt, held owner
  lock, old IPC or pre-existing backup blocks replacement. The source snapshot includes byte and
  mtime comparisons. Unknown owner is never stopped automatically.
- Old agent_url from the actually connected vehicle config wins over a different old cloud_url;
  the installed formal config has only cloud_url, the configured ROS setup and relative DB path.
- Import failure leaves installed config/DB/artifacts unchanged. daemon-reload failure restores
  config, existing DB, env and unit and leaves .previous evidence. Docker rollback validates all
  artifact inodes before removing any; it can restore migrated config and remove a newly created DB.
- After reviewed backups are archived in the fixture, redeploy does not import an updated old
  Driving JSON again; DB version remains 11 and its import marker remains unique.
- Never-migrated and existing-installation dry runs do not create DB/directories/backups or change
  file content/mtime. Native/Docker plans point at the same translated control/config/device/DB.

## Rulings and review

Ruling: retain this checkout, its Stage 1 changes and uncommitted delivery, and do not spawn a
reviewer or create a worktree/commit — explicit dispatch instructions override skill defaults.
Cost: the coordinator still needs its independent review before merging.

Ruling: normalize an absolute control-local database path to a relative path in the same deployment
transaction — otherwise the actual shared config could still point into a host-only path inside
Docker despite a correctly mapped validation profile. Cost: this form of otherwise ordinary deploy
also retains config.json.previous; database bytes are untouched by normalization.

Final review: self-review only, as dispatch forbids helper workers. Reviewed plan alignment,
read-only source handling, transaction/receipt rollback, exact owner recognition, runtime paths,
secret isolation and simulation separation. No deferred implementation issue was intentionally left.

The IMU job contract already declares `duration_seconds: Literal[10] = 10`; its duration is
reconstructed on reads rather than added as a job column. Full IMU calibration rows retain their
measured duration_s. This stage did not change that schema or fabricate historical measurements.

## Unverified deployment boundaries

No real Humble SDK, stock/native SLAM installation, serial device, TF, cloud authentication,
Linux /proc, systemd manager or actual Docker bind was exercised. ROS install assets were not moved
or rebuilt. Existing overlay/native executable paths under a retired data root require a verified
installation outside that root or another demonstrated relocation method; copying an install tree
is not proof. Documentation explicitly requires a stopped maintenance-window upgrade and describes
failure/partial-crash recovery from original config/unit/data backups without automatically starting
either owner. Actual deployment and hardware acceptance remain with the coordinator/user.
