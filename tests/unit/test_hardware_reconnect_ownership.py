"""Recovery transitions with controllable clocks and durable resource evidence."""

import json

import pytest


@pytest.mark.parametrize("version", [1, 2])
def test_budget_survives_owner_rebuild_but_resets_with_service(tmp_path, monkeypatch, version):
    import os

    from vehicle_core.module_recovery import RecoveryLedger

    path = tmp_path / "recovery.json"
    ledger = RecoveryLedger(path, run_id="a" * 32)
    initial_file = path.stat()
    module = "motion_receiver"
    for n in range(4):
        owner = f"owner-{n}"
        assert ledger.attempt(module, owner, now=n * 2).allowed
        assert ledger.state(module).retries_used == n
        ledger.failed(module, owner, "exit", now=n * 2)
        ledger.provider_lost(module, cleanup_proven=True)
        assert not ledger.attempt(module, "replacement", now=n * 2 + 1).allowed
    assert ledger.state(module).phase == "exhausted"
    assert not ledger.attempt(module, "replacement", now=100).allowed
    assert ledger.attempt("adapter", "adapter", now=0).allowed
    ledger.failed("adapter", "adapter", "identity", now=0, permanent=True)
    assert ledger.attempt("mapping_runtime", "mapping", now=0).allowed
    ledger.failed("mapping_runtime", "mapping", "input lost", now=0)
    assert ledger.state("adapter").phase == "failed"
    assert ledger.state("mapping_runtime").phase == "backoff"
    assert path.stat().st_ino == initial_file.st_ino
    assert path.stat().st_mtime_ns == initial_file.st_mtime_ns
    expected_records = {"version": 2, "restarts": [], "resources": [], "unconfirmed_cleanup": []}
    assert json.loads(path.read_text()) == expected_records
    if version == 1:
        prior_states = ledger.snapshot().modules
        path.write_text(
            json.dumps(
                {
                    "version": 1,
                    "resource_tracking": True,
                    "modules": [
                        {
                            "state": state.model_dump(mode="json"),
                            "started": state.owner_epoch > 0,
                            "retry_required": state.owner_epoch > 0,
                        }
                        for state in prior_states
                    ],
                }
            )
        )
        legacy_file = path.read_bytes()

        def fail_replace(*args):
            raise OSError("migration interrupted before replacement")

        with monkeypatch.context() as migration:
            migration.setattr(os, "replace", fail_replace)
            blocked = RecoveryLedger(path, run_id="b" * 32, tolerate_corruption=True)
            assert blocked.unavailable and not blocked.attempt(module, "replacement", now=0).allowed
        assert path.read_bytes() == legacy_file
        assert list(tmp_path.iterdir()) == [path]

    before_reload = path.stat()
    reloaded = RecoveryLedger(path, run_id="b" * 32)
    assert all(state.phase == "idle" for state in reloaded.snapshot().modules)
    reloaded.waiting("mapping_runtime", "waiting for input")
    assert reloaded.state("mapping_runtime").owner_epoch == 0
    assert reloaded.state("mapping_runtime").phase == "waiting"
    for target in (module, "adapter", "mapping_runtime"):
        permit = reloaded.attempt(target, "replacement", now=0)
        assert permit.allowed and permit.owner_epoch == 1
        assert permit.service_run_id != ledger.run_id
        assert reloaded.state(target).retries_used == 0
    assert json.loads(path.read_text()) == expected_records
    if version == 2:
        assert path.stat().st_ino == before_reload.st_ino
        assert path.stat().st_mtime_ns == before_reload.st_mtime_ns


def test_bad_ledger_does_not_become_free_initial_attempt(tmp_path):
    from vehicle_core.module_recovery import RecoveryLedger

    path = tmp_path / "recovery.json"
    path.write_text("broken")
    path.chmod(0o600)
    with pytest.raises(ValueError, match="ledger"):
        RecoveryLedger(path, run_id="a" * 32)


def test_five_seconds_online_clears_budget_without_sample_age_gate(tmp_path):
    from vehicle_core.module_recovery import RecoveryLedger

    ledger = RecoveryLedger(tmp_path / "recovery.json", run_id="a" * 32)
    ledger.attempt("adapter", "owner", now=0)
    ledger.failed("adapter", "owner", "exit", now=0)
    ledger.attempt("adapter", "owner", now=2)
    # Report generation time is independent of any old algorithm sample.
    for n in range(26):
        now = 3 + n * 0.2
        stable = ledger.healthy("adapter", "owner", now=now, reported_at=now, sequence=n + 1)
        assert stable == (n == 25)
    assert ledger.state("adapter").phase == "healthy"
    assert ledger.state("adapter").retries_used == 0


@pytest.fixture
def recovering_mapping_ledger(tmp_path):
    from vehicle_core.module_recovery import RecoveryLedger

    ledger = RecoveryLedger(tmp_path / "recovery.json", run_id="a" * 32)
    assert ledger.attempt("mapping_runtime", "owner", now=0).allowed
    ledger.failed("mapping_runtime", "owner", "input lost", now=0)
    assert ledger.attempt("mapping_runtime", "owner", now=2).allowed
    assert ledger.state("mapping_runtime").retries_used == 1
    return ledger


def test_duplicate_report_does_not_renew_received_progress(recovering_mapping_ledger):
    ledger = recovering_mapping_ledger
    assert not ledger.probe_required("mapping_runtime", "owner", now=20)  # starting
    assert not ledger.healthy("mapping_runtime", "owner", now=3, reported_at=3, sequence=1)
    assert not ledger.healthy("mapping_runtime", "owner", now=3.9, reported_at=3, sequence=1)
    assert not ledger.probe_required("mapping_runtime", "owner", now=3.99)
    assert ledger.probe_required("mapping_runtime", "owner", now=4)
    assert ledger._progress["mapping_runtime"].received_at == 3
    assert ledger.state("mapping_runtime").retries_used == 1


@pytest.mark.parametrize("reported_at,sequence", [(3.5, 1), (4.25, 2)], ids=["duplicate", "future"])
def test_invalid_report_does_not_renew_online_progress(
    recovering_mapping_ledger, reported_at, sequence
):
    ledger = recovering_mapping_ledger
    ledger.healthy("mapping_runtime", "owner", now=3, reported_at=3, sequence=1)
    assert not ledger.healthy(
        "mapping_runtime", "owner", now=4, reported_at=reported_at, sequence=sequence
    )
    assert ledger._progress["mapping_runtime"].received_at == 3
    assert ledger.probe_required("mapping_runtime", "owner", now=4)
    assert ledger.state("mapping_runtime").retries_used == 1


def test_probe_response_confirms_stable_online_without_inventing_data(recovering_mapping_ledger):
    ledger = recovering_mapping_ledger
    module, owner = "mapping_runtime", "owner"
    ledger.healthy(module, owner, now=3, reported_at=3, sequence=1)
    assert ledger.probe_required(module, owner, now=4)
    assert ledger.state(module).retries_used == 1
    for now in range(4, 9):
        ledger.confirmed_response(module, owner, now=now)
    progress = ledger.progress(module)
    assert (progress.received_at, progress.reported_at, progress.sequence) == (8, 3, 1)
    assert ledger.state(module).phase == "healthy"
    assert ledger.state(module).retries_used == 0


def test_late_source_report_from_previous_attempt_cannot_start_new_owner(tmp_path):
    from vehicle_core.module_recovery import RecoveryLedger

    ledger = RecoveryLedger(tmp_path / "recovery.json", run_id="a" * 32)
    module, owner = "chassis_driver", "same-wrapper"
    first = ledger.attempt(module, owner, now=1)
    ledger.failed(module, owner, "exit", now=2)
    second = ledger.attempt(module, owner, now=4)
    assert not ledger.owner_active(module, owner, first.owner_epoch)
    assert ledger.owner_active(module, owner, second.owner_epoch)
    ledger.observed(module, now=5, reported_at=1.5, sequence=100)
    assert ledger.progress(module) is None
    ledger.observed(module, now=5, reported_at=4.5, sequence=1)
    assert ledger.progress(module).sequence == 1


def test_idle_report_does_not_unlock_nonreplayable_mapping_attempt(recovering_mapping_ledger):
    ledger = recovering_mapping_ledger
    module, owner = "mapping_runtime", "owner"
    ledger.failed(module, owner, "no checkpoint", now=3, automatic=False)
    ledger.waiting(module, "idle")
    assert ledger.state(module).phase == "failed"
    assert not ledger.attempt(module, owner, now=10).allowed


def test_manual_restart_idempotent_and_no_new_free_initial(tmp_path):
    from senior_contracts.wire import ModuleRestartBody

    from vehicle_core.module_recovery import RecoveryLedger

    ledger = RecoveryLedger(tmp_path / "recovery.json", run_id="a" * 32)
    for n in range(4):
        assert ledger.attempt("adapter", "owner", now=n * 2).allowed
        ledger.failed("adapter", "owner", "exit", now=n * 2)
    state = ledger.state("adapter")
    body = ModuleRestartBody(
        module_id="adapter",
        restart_id="r1",
        expected_service_run_id="a" * 32,
        expected_owner_epoch=state.owner_epoch,
        expected_state_revision=state.state_revision,
    )
    receipt = ledger.restart(body)
    assert ledger.restart(body) == receipt
    assert ledger.result("r1").status == "pending"
    permit = ledger.attempt("adapter", "new-owner", now=20)
    assert permit.allowed
    assert ledger.state("adapter").retries_used == 1
    with pytest.raises(ValueError, match="foreign"):
        ledger.healthy("adapter", "owner", now=20, reported_at=20, sequence=1)

    restored = RecoveryLedger(ledger.path, run_id="b" * 32)
    assert restored.result("r1").status == "canceled"
    assert restored.restart(body) == receipt
    assert restored.state("adapter").phase == "idle"
    assert not restored.owner_active("adapter", "new-owner", permit.owner_epoch)
    with pytest.raises(ValueError, match="stale recovery state"):
        restored.restart(body.model_copy(update={"restart_id": "r2"}))
    assert restored.attempt("adapter", "fresh", now=0).allowed
    assert restored.state("adapter").retries_used == 0
    assert restored.result("r1").status == "canceled"


def test_worst_utf8_snapshot_fits_private_ipc(tmp_path):
    from vehicle_core.ipc import _encode
    from vehicle_core.module_recovery import MODULES, RecoveryLedger

    ledger = RecoveryLedger(tmp_path / "recovery.json", run_id="a" * 32)
    for module in MODULES:
        ledger.attempt(module, "owner", now=0)
        ledger.failed(module, "owner", "😀" * 24, now=0)
    snapshot = ledger.snapshot()
    from senior_contracts.wire import ModuleRecoveryState

    snapshot.modules = [
        ModuleRecoveryState(
            module_id=row.module_id,
            phase="cleanup_blocked",
            retries_used=3,
            owner_epoch=2**53 - 1,
            state_revision=2**53 - 1,
            failure_id="f" * 32,
            root_cause_module="camera_depth_compressed",
            last_error_at=1.7976931348623157e308,
            reason="😀" * 24,
            can_restart=False,
            restart_block_reason="provider_unavailable",
        )
        for row in snapshot.modules
    ]
    raw = _encode({"v": 1, "ok": True, "data": snapshot.model_dump(mode="json")})
    assert len(raw) - 4 <= 8192


def test_invalid_storage_projects_blocked_without_overwriting_evidence(tmp_path):
    from vehicle_core.module_recovery import RecoveryLedger

    path = tmp_path / "recovery.json"
    path.write_text("broken")
    path.chmod(0o600)
    ledger = RecoveryLedger(path, run_id="a" * 32, tolerate_corruption=True)
    assert all(
        row.phase == "cleanup_blocked" and not row.can_restart for row in ledger.snapshot().modules
    )
    assert not ledger.attempt("adapter", "owner", now=0).allowed
    assert path.read_text() == "broken"


@pytest.mark.parametrize("version", [1, 2])
def test_cleanup_unproven_never_grants_replacement_or_manual_reset(tmp_path, version):
    from senior_contracts.wire import ModuleRestartBody

    from vehicle_core.module_recovery import RecoveryLedger

    ledger = RecoveryLedger(tmp_path / "recovery.json", run_id="a" * 32)
    modules = ("motion_receiver", "sensor_receiver")
    for module in modules:
        assert ledger.attempt(module, "owner", now=0).allowed
        ledger.failed(module, "owner", "provider exited", now=0, cleanup_proven=False)

    module = "motion_receiver"
    state = ledger.state(module)
    assert not ledger.attempt(module, "new", now=100).allowed
    with pytest.raises(ValueError, match="unavailable"):
        ledger.restart(
            ModuleRestartBody(
                module_id=module,
                restart_id="r1",
                expected_service_run_id="a" * 32,
                expected_owner_epoch=state.owner_epoch,
                expected_state_revision=state.state_revision,
            )
        )
    records = {
        "version": 2,
        "restarts": [],
        "resources": [],
        "unconfirmed_cleanup": list(modules),
    }
    assert json.loads(ledger.path.read_text()) == records
    if version == 1:
        ledger.path.write_text(
            json.dumps(
                {
                    "version": 1,
                    "resource_tracking": True,
                    "modules": [
                        {
                            "state": state.model_dump(mode="json"),
                            "started": state.module_id in modules,
                            "retry_required": state.module_id in modules,
                            "blocked_phase": "backoff" if state.module_id in modules else None,
                        }
                        for state in ledger.snapshot().modules
                    ],
                }
            )
        )
    restored = RecoveryLedger(ledger.path, run_id="b" * 32)
    assert json.loads(ledger.path.read_text()) == records
    adapter_scope = ("adapter", "motion_receiver", "mapping_runtime")
    motion_scope = ("motion_stack", "chassis_driver", "lidar_driver", "sensor_receiver")
    assert restored.scope_ready(adapter_scope, now=0)
    assert restored.scope_ready(motion_scope, now=0)
    for ready in ("adapter", "motion_stack", "chassis_driver", "lidar_driver"):
        assert restored.attempt(ready, "new", now=0).allowed
        assert restored.state(ready).retries_used == 0
    for module in modules:
        assert restored.state(module).restart_block_reason == "cleanup_unproven"
        assert restored.state(module).retries_used == 0
        assert not restored.attempt(module, "new", now=0).allowed

    restored.failed("adapter", "new", "provider exited", now=0, cleanup_proven=False)
    next_run = RecoveryLedger(ledger.path, run_id="c" * 32)
    assert next_run.scope_ready(adapter_scope, now=0)
    assert not next_run.attempt("adapter", "replacement", now=0).allowed


def test_owned_registry_never_signals_reused_or_foreign_pid(monkeypatch):
    import os

    import vehicle_core.owned_processes as owned

    original = owned.ProcessIdentity(1000, 1, 1, os.getuid())
    tree = owned.OwnedProcesses(original, run_id="a", lease="stable-device")
    monkeypatch.setattr(tree, "discover", lambda: None)
    monkeypatch.setattr(
        owned, "identity", lambda pid: owned.ProcessIdentity(pid, 2, 1, os.getuid())
    )
    signals = []
    monkeypatch.setattr(os, "kill", lambda *args: signals.append(args))
    with pytest.raises(RuntimeError, match="ownership changed"):
        tree.stop_blocking()
    assert signals == []


def test_process_snapshot_is_shared_and_keeps_reparented_births(monkeypatch, tmp_path):
    import os
    from dataclasses import replace

    import vehicle_core.owned_processes as owned
    from vehicle_core.process_snapshot import ProcessSnapshotCollector, ProcessSnapshotReader

    uid = os.getuid()
    service = owned.ProcessIdentity(100, 1, 1, uid)
    root = owned.ProcessIdentity(101, 2, 100, uid)
    middle = owned.ProcessIdentity(102, 3, 101, uid)
    escaped = owned.ProcessIdentity(103, 4, 102, uid, group=103)
    sibling = owned.ProcessIdentity(104, 5, 100, uid)
    reused = replace(root, birth=6)
    scans = iter(
        [
            (service, root, middle, escaped, sibling),
            (service, reused, replace(escaped, parent=1), sibling),
            (service, reused, sibling),
        ]
    )
    table_reads = []

    def collect(**options):
        assert options == {"strict": True}
        table_reads.append(True)
        return {row.pid: row for row in next(scans)}

    monkeypatch.setattr(owned, "collect_process_table", collect)
    path = tmp_path / "processes"
    source = ProcessSnapshotCollector(service, "run", path)
    reader = ProcessSnapshotReader("run", path)
    delayed = owned.OwnedProcesses(root, run_id="run", lease="old", source=reader)
    other = owned.OwnedProcesses(sibling, run_id="run", lease="sibling", source=source)
    source.collect()
    source.collect()
    newer = owned.OwnedProcesses(reused, run_id="run", lease="new", source=reader)
    for tree in (delayed, other, newer):
        tree.discover()
        tree.discover()
    assert len(table_reads) == 2
    assert set(delayed.members.values()) == {root, middle, escaped}
    assert set(other.members.values()) == {sibling}
    assert set(newer.members.values()) == {reused}
    source.collect()
    snapshot = reader.read()
    assert snapshot is not None
    assert (root.pid, root.birth) not in snapshot.children
    assert escaped in delayed.members.values()


def test_process_snapshot_retains_lineage_across_failed_collection(monkeypatch, tmp_path):
    import os

    import vehicle_core.owned_processes as owned
    from vehicle_core.process_snapshot import ProcessSnapshotCollector, ProcessSnapshotReader

    uid = os.getuid()
    service = owned.ProcessIdentity(100, 1, 1, uid)
    root = owned.ProcessIdentity(101, 2, 100, uid)
    child = owned.ProcessIdentity(102, 3, 101, uid)
    rows = {row.pid: row for row in (service, root, child)}

    def collect(*, strict):
        assert strict
        if not rows:
            raise PermissionError("incomplete process table")
        return rows

    monkeypatch.setattr(owned, "collect_process_table", collect)
    path = tmp_path / "processes"
    source = ProcessSnapshotCollector(service, "run", path)
    reader = ProcessSnapshotReader("run", path)
    tree = owned.OwnedProcesses(root, run_id="run", lease="root", source=reader)
    source.collect()
    rows = {}
    source.collect()
    assert reader.read() is None
    rows = {service.pid: service, child.pid: owned.ProcessIdentity(102, 3, 1, uid)}
    source.collect()
    assert reader.read() is not None
    assert not tree.discover()
    assert tree.members[child.pid, child.birth] == child


async def test_process_snapshot_collector_runs_serially_off_event_loop(monkeypatch, tmp_path):
    import asyncio
    import os
    import threading
    import time
    from itertools import pairwise

    import vehicle_core.owned_processes as owned
    from vehicle_core.process_snapshot import ProcessSnapshotCollector

    service = owned.ProcessIdentity(100, 1, 1, os.getuid())
    starts = []
    finished = []
    stopping = asyncio.Event()
    loop = asyncio.get_running_loop()
    loop_thread = threading.get_ident()

    def collect(*, strict):
        assert strict
        assert threading.get_ident() != loop_thread
        assert len(starts) == len(finished)
        starts.append(time.monotonic())
        finished.append(True)
        if len(starts) == 3:
            loop.call_soon_threadsafe(stopping.set)
        return {service.pid: service}

    monkeypatch.setattr(owned, "collect_process_table", collect)
    source = ProcessSnapshotCollector(service, "run", tmp_path / "processes")
    await asyncio.wait_for(source.run(stopping), timeout=2)
    assert len(starts) == 3
    assert all(after - before >= 0.049 for before, after in pairwise(starts))


@pytest.mark.parametrize("failure", ["missing", "corrupt", "foreign_run", "stale"])
def test_unavailable_shared_snapshot_cleans_known_births_and_blocks_replacement(
    monkeypatch, tmp_path, failure
):
    import os
    import time

    import vehicle_core.owned_processes as owned
    from vehicle_core.process_snapshot import ProcessSnapshotCollector, ProcessSnapshotReader

    uid = os.getuid()
    service = owned.ProcessIdentity(100, 1, 1, uid)
    root = owned.ProcessIdentity(101, 2, 100, uid)
    child = owned.ProcessIdentity(102, 3, 101, uid, group=102)
    live = {row.pid: row for row in (service, root, child)}
    scans = []

    def collect(**options):
        scans.append(True)
        return live.copy()

    def identity(pid):
        if pid not in live:
            raise FileNotFoundError(pid)
        return live[pid]

    monkeypatch.setattr(owned, "collect_process_table", collect)
    monkeypatch.setattr(owned, "identity", identity)
    path = tmp_path / "processes"
    source = ProcessSnapshotCollector(service, "run", path)
    source.collect()
    reader = ProcessSnapshotReader("run", path)
    tree = owned.OwnedProcesses(root, run_id="run", lease="root", source=reader)
    tree.discover()
    del live[root.pid]
    unseen = owned.ProcessIdentity(103, 4, 102, uid, group=103)
    live[unseen.pid] = unseen
    signals = []

    def kill(pid, number):
        signals.append(pid)
        del live[pid]

    monkeypatch.setattr(os, "kill", kill)
    if failure == "missing":
        path.unlink()
    elif failure == "corrupt":
        path.write_text("[")
    elif failure == "foreign_run":
        ProcessSnapshotCollector(service, "old", path).collect()
    else:
        now = time.monotonic_ns()
        monkeypatch.setattr(time, "monotonic_ns", lambda: now + 10_000_000_000)
    before = len(scans)
    tree.discover()
    tree.discover()
    assert len(scans) == before
    with pytest.raises(owned.OwnedCleanupBlocked, match="snapshot"):
        tree.stop_blocking()
    assert scans[before:] == [True]
    assert signals == [unseen.pid, child.pid]


def test_managed_leaf_has_no_second_retry_budget(tmp_path):
    import os
    import subprocess
    import sys

    path = tmp_path / "starts"
    code = (
        "from pathlib import Path; import sys; p=Path(sys.argv[1]); "
        "p.open('a').write('start\\n'); sys.exit(7)"
    )
    result = subprocess.run(
        [
            sys.executable,
            "-m",
            "vehicle_core.launch_recovery",
            "--",
            sys.executable,
            "-c",
            code,
            str(path),
        ],
        env={
            **os.environ,
            "SENIOR_RECOVERY_BOUNDARY": "motion_stack",
            "PYTHONPATH": "contracts/src",
        },
        timeout=8,
        capture_output=True,
    )
    assert result.returncode == 7, result.stderr.decode()
    assert path.read_text().splitlines() == ["start"]


def test_missing_checkpoint_stops_automatic_replay_but_manual_restart_is_bounded(tmp_path):
    from senior_contracts.wire import ModuleRestartBody

    from vehicle_core.module_recovery import RecoveryLedger

    ledger = RecoveryLedger(tmp_path / "recovery.json", run_id="a" * 32)
    ledger.attempt("mapping_runtime", "owner", now=0)
    ledger.failed("mapping_runtime", "owner", "no complete checkpoint", now=0, automatic=False)
    state = ledger.state("mapping_runtime")
    assert state.phase == "failed" and state.can_restart
    assert not ledger.attempt("mapping_runtime", "owner", now=10).allowed
    ledger.restart(
        ModuleRestartBody(
            module_id="mapping_runtime",
            restart_id="r1",
            expected_service_run_id="a" * 32,
            expected_owner_epoch=state.owner_epoch,
            expected_state_revision=state.state_revision,
        )
    )
    assert ledger.attempt("mapping_runtime", "owner", now=10).allowed
    assert ledger.state("mapping_runtime").retries_used == 1


def test_provider_entry_matches_real_adapter_command_and_rejects_sibling(monkeypatch):
    from pathlib import Path

    from vehicle_core.owned_processes import ProcessIdentity
    from vehicle_core.recovery_transport import provider_entry_allowed

    peer = ProcessIdentity(123, 1, 1, 1)
    monkeypatch.setattr(
        Path,
        "read_bytes",
        lambda _: (
            b"/robot/bin/python\0-c\0"
            b"from senior_robot.agent_adapter import main; main()\0--ros-args\0"
        ),
    )
    assert provider_entry_allowed("motion_receiver", peer)
    assert not provider_entry_allowed("chassis_driver", peer)
    monkeypatch.setattr(Path, "read_bytes", lambda _: b"/robot/bin/python\0safety_node\0")
    assert provider_entry_allowed("sensor_receiver", peer)
    assert not provider_entry_allowed("motion_receiver", peer)


async def test_canceled_late_permit_is_retired_before_caller_can_spawn(monkeypatch, tmp_path):
    import asyncio

    import vehicle_core.recovery_transport as transport
    from vehicle_core.module_recovery import AttemptPermit

    entered, release = asyncio.Event(), asyncio.Event()
    actions = []

    class Client:
        def __init__(self, *args, **kwargs):
            pass

        async def exchange(self, request: transport.ProviderRequest) -> object:
            assert request.type == "module.provider"
            assert request.action in {"attempt", "settle"}
            actions.append((request.action, request.owner_epoch))
            assert request.attempt_sequence == 1
            if request.action == "attempt":
                entered.set()
                await release.wait()
                return transport.ProviderReply(
                    ok=True,
                    permit=AttemptPermit(
                        allowed=True, service_run_id="a" * 32, owner_epoch=2, state_revision=3
                    ),
                ).model_dump()
            return transport.ProviderReply(ok=True).model_dump()

        async def close(self):
            pass

    monkeypatch.setattr(transport, "IpcClient", Client)
    provider = transport.RecoveryProviderClient(
        "mapping_runtime", path=tmp_path / "service.sock", run_id="a" * 32
    )
    task = asyncio.create_task(provider.request("attempt"))
    try:
        await entered.wait()
        assert not (await provider.request("attempt")).ok
        task.cancel()
        release.set()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert actions == [("attempt", 0), ("settle", 0)]
    finally:
        provider.close()


def test_prior_run_independent_owned_session_blocks_new_spawn_until_exit(monkeypatch, tmp_path):
    import os
    import time

    import vehicle_core.owned_processes as owned
    from vehicle_core.module_recovery import RecoveryLedger

    path = tmp_path / "recovery.json"
    ledger = RecoveryLedger(path, run_id="a" * 32)
    ledger.attempt("motion_stack", "parent", now=0)
    for retry in range(4):
        assert ledger.attempt("chassis_driver", "prefix", now=retry * 2).allowed
        if retry < 3:
            ledger.failed("chassis_driver", "prefix", "driver exited", now=retry * 2)
    ledger.register_resource("motion_stack", 1000, 11, os.getuid(), 1000)
    ledger.register_resource("chassis_driver", 2000, 22, os.getuid(), 2000)
    ledger.failed("chassis_driver", "prefix", "cleanup unknown", now=7, cleanup_proven=False)
    assert ledger.state("chassis_driver").retries_used == 3
    live = {2000: owned.ProcessIdentity(2000, 22, 1, os.getuid(), group=2000)}
    groups = {2000}
    unreadable = set()

    def identity(pid):
        if pid in unreadable:
            raise PermissionError(pid)
        if pid not in live:
            raise FileNotFoundError
        return live[pid]

    monkeypatch.setattr(owned, "identity", identity)
    monkeypatch.setattr(owned, "group_active", groups.__contains__)
    restored = RecoveryLedger(path, run_id="b" * 32)
    now = time.monotonic()
    scope = ("motion_stack", "chassis_driver")
    assert not restored.scope_ready(scope, now=now)
    ledger_with_old_owner = path.read_bytes()
    assert not restored.attempt("chassis_driver", "replacement", now=now).allowed
    assert restored.state("chassis_driver").phase == "cleanup_blocked"
    assert restored.state("chassis_driver").retries_used == 0
    assert path.read_bytes() == ledger_with_old_owner
    # The recorded PID has been recycled but the old group can still contain descendants.
    live[2000] = owned.ProcessIdentity(2000, 33, 1, os.getuid(), group=3000)
    assert not restored.scope_ready(scope, now=now + 1)
    groups.clear()
    unreadable.add(2000)
    assert not restored.scope_ready(scope, now=now + 2)
    unreadable.clear()
    assert restored.scope_ready(scope, now=now + 3)
    permit = restored.attempt("chassis_driver", "replacement", now=now + 3)
    assert permit.allowed and permit.owner_epoch == 1
    assert restored.state("chassis_driver").retries_used == 0
    assert json.loads(path.read_text())["resources"] == []
    assert json.loads(path.read_text())["unconfirmed_cleanup"] == []


def test_ledger_serializes_concurrent_attempt_requests(tmp_path):
    from concurrent.futures import ThreadPoolExecutor

    from vehicle_core.module_recovery import RecoveryLedger

    ledger = RecoveryLedger(tmp_path / "recovery.json", run_id="a" * 32)
    with ThreadPoolExecutor(max_workers=8) as workers:
        replies = list(
            workers.map(lambda n: ledger.attempt("adapter", f"owner-{n}", now=0), range(16))
        )
    assert sum(reply.allowed for reply in replies) == 1
    assert ledger.state("adapter").owner_epoch == 1


async def test_child_cannot_exec_before_durable_resource_registration(monkeypatch, tmp_path):
    import os
    import sys

    import vehicle_core.owned_processes as owned

    marker, executed = tmp_path / "registered", tmp_path / "executed"

    class Registrar:
        def register_resource(self, module, pid, birth, uid, group):
            assert not executed.exists()
            marker.write_text(str(pid))

        def release_resources(self, module):
            pass

    monkeypatch.setattr(owned.sys, "platform", "linux")
    monkeypatch.setattr(
        owned,
        "identity",
        lambda pid: owned.ProcessIdentity(pid, 1, os.getpid(), os.getuid(), group=pid),
    )
    program = (
        "from pathlib import Path; import sys; "
        "assert Path(sys.argv[1]).exists(); Path(sys.argv[2]).write_text('executed')"
    )
    child = await owned.spawn_registered(
        [sys.executable, "-c", program, str(marker), str(executed)],
        {**os.environ, "PYTHONPATH": "contracts/src"},
        module="motion_stack",
        registrar=Registrar(),
    )
    assert await child.wait() == 0
    assert marker.exists() and executed.read_text() == "executed"


@pytest.mark.parametrize("confirmed", [True, False], ids=["confirmed", "still-unconfirmed"])
def test_managed_exit_confirms_lost_release_before_settling_budget(
    monkeypatch, tmp_path, confirmed
):
    import json
    import os
    import signal
    import subprocess
    import sys

    from senior_contracts.wire import ModuleRestartBody

    import vehicle_core.launch_recovery as launch
    import vehicle_core.owned_processes as owned
    from vehicle_core.module_recovery import RecoveryLedger
    from vehicle_core.recovery_transport import ProviderReply, RecoveryProviderClient

    module = "lidar_driver"
    ledger = RecoveryLedger(tmp_path / "recovery.json", run_id="a" * 32)
    for n in range(3):
        assert ledger.attempt(module, "prior", now=n * 2).allowed
        ledger.failed(module, "prior", "driver exited", now=n * 2)
    provider = RecoveryProviderClient(module, path=tmp_path / "unused.sock", run_id=ledger.run_id)
    processes, handlers, releases = [], {}, []
    popen = subprocess.Popen

    def spawn(*args, **kwargs):
        child = popen(*args, **kwargs)
        processes.append(child)
        return child

    def identity(pid):
        child = next(child for child in processes if child.pid == pid)
        if child.poll() is not None:
            raise FileNotFoundError
        return owned.ProcessIdentity(pid, 1, os.getpid(), os.getuid(), group=pid)

    class Owned:
        def __init__(self, root, **kwargs):
            self.root = root

        def discover(self):
            pass

        def stop_blocking(self):
            child = next(child for child in processes if child.pid == self.root.pid)
            if child.poll() is None:
                child.terminate()
            child.wait(timeout=2)

    def install(number, handler):
        previous = handlers.get(number, signal.SIG_DFL)
        handlers[number] = handler
        return previous

    def exchange(request):
        assert request.service_run_id == ledger.run_id and request.claim == provider.claim
        owner = request.claim
        if request.action == "attempt":
            permit = ledger.attempt(module, owner, now=6)
            if not permit.allowed:
                handlers[signal.SIGTERM](signal.SIGTERM, None)
            return ProviderReply(ok=True, permit=permit)
        assert request.owner_epoch == ledger.state(module).owner_epoch == 4
        if request.action == "resource":
            proof = request.resource
            ledger.register_resource(module, proof.pid, proof.birth, os.getuid(), proof.group)
        elif request.action == "poll":
            return ProviderReply(ok=True)
        elif request.action == "release":
            assert request.cleanup_proven and all(child.poll() is not None for child in processes)
            releases.append(request.owner_epoch)
            if len(releases) == 1:
                ledger.release_resources(module)
                assert not ledger.resources_for((module,))
                assert not json.loads(ledger.path.read_text())["resources"]
                raise OSError("release committed but reply lost")
            if not confirmed:
                raise OSError("confirmation unavailable")
            ledger.release_resources(module)
        elif request.action == "failed":
            ledger.failed(
                module, owner, request.reason, now=6, cleanup_proven=request.cleanup_proven
            )
        else:
            raise AssertionError(request.action)
        return ProviderReply(ok=True)

    monkeypatch.setenv("PYTHONPATH", "contracts/src")
    monkeypatch.setenv("SENIOR_RECOVERY_SOCKET", str(provider.path))
    monkeypatch.setenv("SENIOR_RECOVERY_RUN", provider.run_id)
    monkeypatch.setattr(provider, "_exchange_blocking", exchange)
    monkeypatch.setattr(launch, "RecoveryProviderClient", lambda module: provider)
    monkeypatch.setattr(launch.sys, "platform", "linux")
    monkeypatch.setattr(launch, "OwnedProcesses", Owned)
    monkeypatch.setattr(launch, "identity", identity)
    monkeypatch.setattr(owned, "identity", identity)
    monkeypatch.setattr(owned, "group_active", lambda group: False)
    monkeypatch.setattr(launch.subprocess, "Popen", spawn)
    monkeypatch.setattr(launch.signal, "signal", install)
    monkeypatch.setattr(launch, "child_lifetime", lambda parent: None)
    monkeypatch.setattr(launch, "_RETRY_DELAY", 0)
    try:
        assert (
            launch.run_node([sys.executable, "-c", "raise SystemExit(10)"], module_id=module) == 0
        )
        state = ledger.state(module)
        assert state.phase == ("exhausted" if confirmed else "cleanup_blocked")
        assert state.retries_used == 3 and state.owner_epoch == 4
        assert state.can_restart is confirmed
        assert not ledger.attempt(module, provider.claim, now=100).allowed
        assert len(processes) == 1 and processes[0].returncode == 10
        assert len(releases) <= 2
        if not confirmed:
            with pytest.raises(ValueError, match="unavailable"):
                ledger.restart(
                    ModuleRestartBody(
                        module_id=module,
                        restart_id="blocked",
                        expected_service_run_id=ledger.run_id,
                        expected_owner_epoch=state.owner_epoch,
                        expected_state_revision=state.state_revision,
                    )
                )
    finally:
        provider.close()
        for child in processes:
            if child.poll() is None:
                child.terminate()
            child.wait(timeout=2)


def test_adapter_inherited_prefix_registers_before_exec_and_runs_only_once(monkeypatch, tmp_path):
    import os
    import subprocess
    import sys
    from concurrent.futures import Future

    import vehicle_core.launch_recovery as launch
    from vehicle_core.owned_processes import ProcessIdentity
    from vehicle_core.recovery_transport import ProviderReply

    registered = tmp_path / "registered"
    executed = tmp_path / "executed"
    processes, actions = [], []
    popen = subprocess.Popen

    def spawn(*args, **kwargs):
        child = popen(*args, **kwargs)
        processes.append(child)
        return child

    class Provider:
        run_id = "a" * 32

        def __init__(self, module):
            assert module == "adapter"

        def submit(self, action, **kwargs):
            actions.append(action)
            assert action == "owned", "leaf must not acquire a separate retry budget"
            registered.write_text(str(kwargs["resource"].pid))
            result = Future()
            result.set_result(ProviderReply(ok=True))
            return result

        def close(self):
            pass

    class Owned:
        def __init__(self, root, **kwargs):
            self.root = root

        def discover(self):
            pass

        def stop_blocking(self):
            child = next(child for child in processes if child.pid == self.root.pid)
            if child.poll() is None:
                child.terminate()
            child.wait(timeout=2)

    monkeypatch.setenv("PYTHONPATH", "contracts/src")
    monkeypatch.setenv("SENIOR_RECOVERY_SOCKET", str(tmp_path / "unused.sock"))
    monkeypatch.setenv("SENIOR_RECOVERY_RUN", "a" * 32)
    monkeypatch.setenv("SENIOR_RECOVERY_RESOURCE_MODULE", "adapter")
    monkeypatch.setattr(launch.sys, "platform", "linux")
    monkeypatch.setattr(launch, "RecoveryProviderClient", Provider)
    monkeypatch.setattr(launch, "OwnedProcesses", Owned)
    monkeypatch.setattr(
        launch, "identity", lambda pid: ProcessIdentity(pid, 1, os.getpid(), os.getuid(), group=pid)
    )
    monkeypatch.setattr(launch.subprocess, "Popen", spawn)
    monkeypatch.setattr(launch, "child_lifetime", lambda parent: None)
    program = (
        "from pathlib import Path; import sys; "
        "assert Path(sys.argv[1]).exists(); Path(sys.argv[2]).write_text('once'); sys.exit(10)"
    )
    try:
        assert (
            launch.run_node([sys.executable, "-c", program, str(registered), str(executed)]) == 10
        )
        assert actions == ["owned"] and len(processes) == 1
        assert executed.read_text() == "once"
    finally:
        for child in processes:
            if child.poll() is None:
                child.terminate()
            child.wait(timeout=2)


@pytest.mark.parametrize("async_owner", [False, True])
def test_owned_cleanup_accepts_exit_between_scan_and_signal(monkeypatch, async_owner):
    import asyncio
    import os

    import vehicle_core.owned_processes as owned

    root = owned.ProcessIdentity(1000, 1, 1, os.getuid())
    tree = owned.OwnedProcesses(root, run_id="a", lease="stable-device")
    monkeypatch.setattr(tree, "discover", lambda: True)
    checks = 0

    def identity(pid):
        nonlocal checks
        assert pid == root.pid
        checks += 1
        if checks == 1:
            return root
        if checks == 2:
            raise ProcessLookupError(3, "No such process")
        raise FileNotFoundError(pid)

    def unexpected_signal(*args):
        pytest.fail(f"signaled an exited process: {args}")

    monkeypatch.setattr(owned, "identity", identity)
    monkeypatch.setattr(os, "kill", unexpected_signal)
    if async_owner:
        asyncio.run(tree.stop())
    else:
        tree.stop_blocking()
    assert checks == 3


def test_cleanup_waits_for_shared_snapshot_after_a_delayed_publication(monkeypatch, tmp_path):
    import os
    import time

    import vehicle_core.owned_processes as owned
    from vehicle_core.process_snapshot import ProcessSnapshotCollector, ProcessSnapshotReader

    uid = os.getuid()
    service = owned.ProcessIdentity(100, 1, 1, uid)
    root = owned.ProcessIdentity(101, 2, 100, uid, group=101)
    live = {row.pid: row for row in (service, root)}
    path = tmp_path / "processes"
    now = 1_000_000_000
    monkeypatch.setattr(time, "monotonic_ns", lambda: now)
    monkeypatch.setattr(owned, "collect_process_table", lambda **_: live.copy())

    def identity(pid):
        if pid not in live:
            raise FileNotFoundError(pid)
        return live[pid]

    monkeypatch.setattr(owned, "identity", identity)
    monkeypatch.setattr(os, "kill", lambda pid, _: live.pop(pid))
    source = ProcessSnapshotCollector(service, "run", path)
    source.collect()
    tree = owned.OwnedProcesses(
        root, run_id="run", lease="mapping", source=ProcessSnapshotReader("run", path)
    )

    def publish_after_delay(_):
        nonlocal now
        now += 50_000_000
        source.collect()

    monkeypatch.setattr(time, "sleep", publish_after_delay)
    now += 300_000_000
    assert not tree.discover()
    tree.stop_blocking()
    assert not tree.remaining()
    assert tree.discover()
