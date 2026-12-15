"""Directory selection, deployment boundaries and container process ownership."""

import json
import tempfile
from pathlib import Path

import pytest
import vehicle_manager.operator_cli as cli
from vehicle_manager import cli as cli_owner


@pytest.fixture
def control_dir():
    with tempfile.TemporaryDirectory(prefix="senior-cli-") as directory:
        yield Path(directory).resolve()


def configure_legacy(root, **fields):
    config = {
        "kind": "real",
        "project_dir": "/opt/robot",
        "cloud_url": "wss://example.test/ws/agent",
        "minimal_vehicle_config": str(root / "vehicle-data/vehicle.json"),
        "minimal_vehicle_lidar_overlay": str(root / "vehicle-data/overlay"),
    }
    data = root / "vehicle-data"
    data.mkdir(exist_ok=True)
    overlay = data / "overlay"
    overlay.mkdir(exist_ok=True)
    (overlay / "local_setup.bash").write_text(":")
    (overlay / "live-n10plus.yaml").write_text("existing overlay")
    (data / "vehicle.json").write_text(
        json.dumps(
            {
                "agent_url": "wss://example.test/ws/agent",
                "robot_id": "unit-a",
                "scan_topic": "/fixture/scan",
                "twist_topic": "/fixture/cmd_vel",
                "scan_sectors": {
                    "yaw_offset_rad": 0,
                    "front_half_angle_rad": 0.3,
                    "rear_half_angle_rad": 0.3,
                },
                "driving": {
                    "low_linear_mps": 0.1,
                    "high_linear_mps": 0.2,
                    "low_angular_rps": 0.2,
                    "high_angular_rps": 0.4,
                    "reverse_linear_mps": 0.1,
                },
            }
        )
    )
    credential = root / "device.json"
    if not credential.exists():
        credential.write_text('{"robot_id":"unit-a","device_token":"private-token"}')
        credential.chmod(0o600)
    config.update(fields)
    (root / "config.json").write_text(json.dumps(config))
    return root / "config.json"


def configure(root, **fields):
    path = configure_legacy(root)
    profile = json.loads(path.read_text())
    vehicle = json.loads((root / "vehicle-data/vehicle.json").read_text())
    profile.pop("minimal_vehicle_config")
    profile["lidar_overlay"] = profile.pop("minimal_vehicle_lidar_overlay")
    profile["ros_setup"] = "/custom/ros/setup.bash"
    vehicle.pop("agent_url")
    profile.update(vehicle)
    profile.update(fields)
    path.write_text(json.dumps(profile))
    return path


def test_default_directory_reads_config_and_derives_data_paths(control_dir, monkeypatch):
    monkeypatch.setenv("HOME", str(control_dir))
    root = control_dir / "senior-control"
    root.mkdir(mode=0o700)
    configure(root)
    seen = []

    def doctor(profile):
        seen.append(profile)
        return 0

    monkeypatch.setattr(cli, "_doctor", doctor)
    assert cli.main(["doctor"]) == 0
    assert seen[0].credentials == root / "device.json"
    assert seen[0].database == root / "vehicle.db"
    assert seen[0].socket == root / "agent.sock"


def test_explicit_directory_does_not_read_default_home(control_dir, monkeypatch):
    configure(control_dir)
    monkeypatch.setenv("HOME", "/nonexistent")
    monkeypatch.setattr(cli, "_doctor", lambda p: 0 if p.control_dir == control_dir else 1)
    assert cli.main(["doctor", "--control-dir", str(control_dir)]) == 0


def test_directory_profile_rejects_scattered_data_paths(control_dir, monkeypatch):
    configure(control_dir, database="/elsewhere/agent.db")
    monkeypatch.setattr(cli, "_doctor", lambda _: pytest.fail("accepted scattered data"))
    assert cli.main(["doctor", "--control-dir", str(control_dir)]) == 1


def test_container_flag_defaults_to_ros2(control_dir, monkeypatch):
    configure(control_dir)
    seen = []
    monkeypatch.setattr(cli, "_deploy", lambda p, path, **kw: seen.append(p) or 0)
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--container", "--dry-run"]) == 0
    assert seen[0].container == "ros2"
    assert (
        cli.main(["deploy", "--control-dir", str(control_dir), "--container", "other", "--dry-run"])
        == 0
    )
    assert seen[1].container == "other"


def test_profile_and_directory_cannot_be_selected_together(control_dir):
    config = configure(control_dir)
    with pytest.raises(SystemExit) as error:
        cli.main(["doctor", "--control-dir", str(control_dir), "--profile", str(config)])
    assert error.value.code == 2


def test_native_plan_uses_one_root_and_project_venv(control_dir):
    from vehicle_manager.deployment import render_service

    config = configure(control_dir)
    profile = cli.load_profile(config, control_dir=control_dir)
    unit = render_service(profile, "wheeltec", container_root=None)
    assert "/opt/robot/.venv/bin/python" in unit
    assert "/deploy/vehicle-runtime.sh run --config" in unit
    assert "senior_robot.service_runtime" not in unit
    assert "KillMode=mixed" in unit
    assert "Restart=on-failure" not in unit
    assert "TimeoutStopSec=55" in unit
    assert f"ReadWritePaths={control_dir}" in unit
    assert "ProtectHome=read-only" in unit
    assert "/etc/senior-control" not in unit
    assert "/var/lib/senior-control" not in unit
    assert "docker exec" not in unit
    assert f"--config {control_dir}/config.json" in unit
    assert "--ros-setup /custom/ros/setup.bash" in unit
    assert "minimal" not in unit


def test_docker_plan_passes_host_env_file_and_stops_only_agent(control_dir):
    from vehicle_manager.deployment import environment, render_service, runtime_profile

    config = configure(control_dir, container="ros2")
    profile = cli.load_profile(config, control_dir=control_dir)
    unit = render_service(profile, "wheeltec", container_root=Path("/state/senior-control"))
    assert f"--env-file {control_dir}/agent.env" in unit
    assert "/opt/robot/.venv/bin/python" in unit
    assert "/deploy/vehicle-runtime.sh run --config" in unit
    assert "senior_robot.service_runtime" not in unit
    assert "/deploy/vehicle-supervise.py stop --live-dir" in unit
    assert "docker stop" not in unit
    assert "docker kill" not in unit
    env = environment(profile, Path("/state/senior-control"))
    assert "private-token" not in env
    assert "SENIOR_AGENT_SOCKET" not in env
    assert "--credentials /state/senior-control/device.json" in unit
    assert "--config /state/senior-control/config.json" in unit
    assert runtime_profile(profile, Path("/state/senior-control")).database == Path(
        "/state/senior-control/vehicle.db"
    )


def test_container_mapping_uses_deepest_bind_and_refuses_unshared_root(control_dir):
    from vehicle_manager.deployment import container_directory

    mounts = [
        {"Type": "bind", "Source": str(control_dir.parent), "Destination": "/shared", "RW": True},
        {"Type": "bind", "Source": str(control_dir), "Destination": "/state", "RW": True},
    ]
    assert container_directory(control_dir, mounts) == Path("/state")
    with pytest.raises(ValueError, match="bind"):
        container_directory(Path("/not/shared"), mounts)
    mounts[1]["RW"] = False
    with pytest.raises(ValueError, match="writable"):
        container_directory(control_dir, mounts)


def test_dry_run_prints_plan_without_writing_or_starting(control_dir, monkeypatch, capsys):
    configure(control_dir)
    monkeypatch.setattr(cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("mutated system"))
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--dry-run"]) == 0
    text = capsys.readouterr().out
    assert "/opt/robot/.venv/bin/python" in text
    assert str(control_dir / "agent.env") in text
    assert sorted(p.name for p in control_dir.iterdir()) == [
        "config.json",
        "device.json",
        "vehicle-data",
    ]


def test_invalid_container_name_is_rejected_before_external_commands(control_dir, monkeypatch):
    configure(control_dir)
    monkeypatch.setattr(
        cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("ran external command")
    )
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--container", "bad/name"]) != 0


def test_native_deploy_writes_only_into_control_root_and_links_unit(control_dir, monkeypatch):
    import os
    from types import SimpleNamespace

    project = control_dir / "project"
    python = project / ".venv/bin/python"
    python.parent.mkdir(parents=True)
    python.write_text("#!/bin/sh\nexit 0\n")
    python.chmod(0o700)
    configure(control_dir, project_dir=str(project))
    credential = control_dir / "device.json"
    credential.write_text('{"robot_id":"unit-a","device_token":"private-token"}')
    credential.chmod(0o600)
    unit_root = control_dir / "systemd"
    unit_root.mkdir()
    calls = []

    def systemctl(argv, **kwargs):
        calls.append(argv)
        if argv[:2] == ["systemctl", "is-enabled"]:
            return SimpleNamespace(returncode=1, stdout="disabled")
        if argv[:2] == ["systemctl", "show"]:
            return SimpleNamespace(
                returncode=0, stdout="ActiveState=inactive\nMainPID=0\nControlPID=0"
            )
        return SimpleNamespace(returncode=0, stdout="")

    monkeypatch.setattr(cli, "UNIT_ROOT", unit_root)
    monkeypatch.setattr(cli_owner.sys, "platform", "linux")
    monkeypatch.setattr(cli_owner.os, "geteuid", lambda: 0)
    monkeypatch.setattr(cli_owner.subprocess, "run", systemctl)
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 0
    services = list(control_dir.glob("*.service"))
    assert len(services) == 1
    assert ["systemctl", "link", str(services[0])] in calls
    assert calls[-1] == ["systemctl", "daemon-reload"]
    assert all("start" not in call for call in calls)
    assert f"User={os.getuid()}" in services[0].read_text()
    assert (control_dir / "agent.env").stat().st_mode & 0o777 == 0o600
    assert "private-token" not in (control_dir / "agent.env").read_text()
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1
    assert credential.read_text().endswith('"private-token"}')


def test_docker_dry_run_maps_runtime_paths_without_starting_container(
    control_dir, monkeypatch, capsys
):
    from types import SimpleNamespace

    configure(control_dir)
    calls = []

    def docker(argv, **kwargs):
        calls.append(argv)
        if argv[:2] != ["docker", "inspect"]:
            assert "vehicle_manager.vehicle_runtime" in argv
            return SimpleNamespace(returncode=0, stdout="")
        return SimpleNamespace(
            stdout=json.dumps(
                [
                    {
                        "State": {"Running": True},
                        "Mounts": [
                            {
                                "Type": "bind",
                                "Source": str(control_dir),
                                "Destination": "/runtime",
                                "RW": True,
                            }
                        ],
                    }
                ]
            ),
            returncode=0,
        )

    monkeypatch.setattr(cli_owner.subprocess, "run", docker)
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--container", "--dry-run"]) == 0
    assert len(calls) == 2
    assert "--credentials /runtime/device.json" in capsys.readouterr().out
    assert sorted(p.name for p in control_dir.iterdir()) == [
        "config.json",
        "device.json",
        "vehicle-data",
    ]


def test_simulation_worker_reads_unified_configuration(control_dir, monkeypatch):
    import vehicle_manager.simulation_runtime as simulation_cli

    setup = control_dir / "setup.bash"
    setup.write_text("")
    config = configure(control_dir, kind="simulation", ros_setup=str(setup), ros_domain=88)
    credential = control_dir / "device.json"
    credential.write_text('{"robot_id":"unit-a","device_token":"secret"}')
    credential.chmod(0o600)
    seen = []

    async def supervise(profile, credentials, *, headless):
        seen.append(profile)
        return 0

    monkeypatch.setattr(simulation_cli, "supervise", supervise)
    assert simulation_cli.main(config) == 0
    assert seen[0].socket == control_dir / "agent.sock"
    assert seen[0].database == control_dir / "agent.db"


def owned_installation(root, monkeypatch, *, legacy=True):
    """Real filesystem artifacts; replace only host effects, never runtime validation."""
    from types import SimpleNamespace

    from vehicle_manager import deployment

    project = root / "project"
    python = project / ".venv/bin/python"
    python.parent.mkdir(parents=True)
    python.write_text("#!/bin/sh\nexit 0\n")
    python.chmod(0o700)
    configure_profile = configure_legacy if legacy else configure
    path = configure_profile(root, project_dir=str(project), ros_setup="/custom/ros/setup.bash")
    if legacy:
        overlay = root / "installed-overlay"
        overlay.mkdir()
        for name in ("local_setup.bash", "live-n10plus.yaml"):
            (overlay / name).write_text(":")
        value = json.loads(path.read_text())
        value["lidar_overlay"] = str(overlay)
        path.write_text(json.dumps(value))
    profile = cli.load_profile(path, control_dir=root)
    unit = cli._unit(path)
    units = root / "systemd"
    units.mkdir()
    (root / unit).write_text(
        deployment._legacy_render_service(profile, str(root.stat().st_uid), container_root=None)
    )
    (root / unit).chmod(0o644)
    (root / "agent.env").write_text(deployment._legacy_environment(profile, root))
    (root / "agent.env").chmod(0o600)
    (units / unit).symlink_to(root / unit)
    (root / "module-recovery.json").write_text(
        '{"version":2,"restarts":[],"resources":[],"unconfirmed_cleanup":[]}'
    )
    calls = []

    def effects(argv, **kwargs):
        calls.append((argv, kwargs))
        if argv[:2] == ["systemctl", "is-enabled"]:
            return SimpleNamespace(returncode=1, stdout="disabled")
        if argv[:2] == ["systemctl", "show"]:
            return SimpleNamespace(
                returncode=0, stdout="ActiveState=inactive\nMainPID=0\nControlPID=0"
            )
        return SimpleNamespace(returncode=0, stdout="")

    monkeypatch.setattr(cli, "UNIT_ROOT", units)
    monkeypatch.setattr(cli_owner, "UNIT_ROOT", units)
    monkeypatch.setattr(cli_owner.sys, "platform", "linux")
    monkeypatch.setattr(cli_owner.os, "geteuid", lambda: 0)
    monkeypatch.setattr(cli_owner.subprocess, "run", effects)
    return profile, unit, units, calls


def test_owned_stopped_upgrade_retains_identity_data_and_previous_files(control_dir, monkeypatch):
    import sqlite3

    profile, unit, units, calls = owned_installation(control_dir, monkeypatch)
    config = control_dir / "vehicle-data/vehicle.json"
    values = json.loads(config.read_text())
    values.update(
        odom_topic="/fixture/odom",
        mapping={
            "storage_path": "maps",
            "map_frame": "fixture_map",
            "odom_frame": "fixture_odom",
            "base_frame": "fixture_base",
        },
        imu_calibration={"output_path": "vehicle-imu.json"},
    )
    config.write_text(json.dumps(values))
    maps = config.parent / "maps"
    maps.mkdir()
    database = maps / "maps.sqlite3"
    with sqlite3.connect(database) as connection:
        connection.executescript("""
            CREATE TABLE maps (id TEXT PRIMARY KEY,name TEXT,version INTEGER,
                checkpoint_id TEXT,saved_at REAL,geometry TEXT,raster BLOB,
                posegraph BLOB,scan_data BLOB,grid_id TEXT);
            CREATE TABLE selection (singleton INTEGER PRIMARY KEY,map_id TEXT,generation INTEGER);
            CREATE TABLE operations (id TEXT PRIMARY KEY,command TEXT,
                generation INTEGER,error TEXT);
            INSERT INTO maps VALUES ('saved','Saved',7,'cut',123,NULL,NULL,X'6162',X'6364',NULL);
            INSERT INTO selection VALUES (1,'saved',9);
            INSERT INTO operations VALUES ('receipt','fingerprint',9,NULL);
        """)
    driving = config.parent / "vehicle.json.driving.json"
    driving.write_text(json.dumps({"version": 11, "driving": values["driving"]}))
    calibration = config.parent / "vehicle-imu.json"
    from dataclasses import asdict

    from minimal_vehicle.imu_calibration import Calibration

    calibration.write_text(
        json.dumps(
            asdict(
                Calibration(
                    robot_id="unit-a",
                    source_topic="/imu/data_raw",
                    frame_id="gyro",
                    bias_z_rad_s=0.001,
                    sample_count=100,
                    duration_seconds=1,
                    stamp_span_seconds=0.95,
                    receipt_span_seconds=0.95,
                    minimum_rad_s=0.001,
                    maximum_rad_s=0.001,
                    stddev_rad_s=0,
                )
            )
        )
    )
    jobs = config.parent / "vehicle-imu.json.jobs.json"
    jobs.write_text(
        json.dumps(
            {
                "version": 1,
                "robot_id": "unit-a",
                "source_topic": "/imu/data_raw",
                "latest": "old",
                "jobs": {
                    "old": {
                        "status": {
                            "job_id": "old",
                            "state": "saved",
                            "summary": {"sample_count": 100, "bias_z_rad_s": 0.001},
                        }
                    }
                },
            }
        )
    )
    (control_dir / "agent.db").write_bytes(b"old full stack database untouched")
    protected = [
        profile.credentials,
        control_dir / "agent.db",
        config,
        control_dir / "module-recovery.json",
        database,
        driving,
        calibration,
        jobs,
    ]
    before = {path: path.read_bytes() for path in protected}
    previous = (control_dir / unit).read_bytes()
    previous_config = (control_dir / "config.json").read_bytes()
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 0
    assert (units / unit).resolve() == control_dir / unit
    assert "/deploy/vehicle-runtime.sh run" in (units / unit).read_text()
    assert (control_dir / (unit + ".previous")).read_bytes() == previous
    assert all(path.read_bytes() == contents for path, contents in before.items())
    assert (control_dir / "config.json.previous").read_bytes() == previous_config
    new = json.loads((control_dir / "config.json").read_bytes())
    assert new["database"] == "vehicle.db"
    assert new["ros_setup"] == "/custom/ros/setup.bash"
    assert "minimal_vehicle_config" not in new and "agent_url" not in new
    assert "storage_path" not in new["mapping"] and "output_path" not in new["imu_calibration"]
    assert not (control_dir / "vehicle.db").exists()
    assert all("start" not in argv for argv, _ in calls)
    # Recovery evidence is never overwritten by a second attempt.
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1


@pytest.mark.parametrize(
    "damage", ["unit", "environment", "link", "ledger", "ledger_missing", "socket", "backup"]
)
def test_upgrade_refuses_unknown_or_unconfirmed_ownership(control_dir, monkeypatch, damage):
    _, unit, units, calls = owned_installation(control_dir, monkeypatch)
    if damage == "unit":
        with (control_dir / unit).open("a") as handle:
            handle.write("# foreign change\n")
    elif damage == "environment":
        (control_dir / "agent.env").write_text("OTHER_CONFIG=true\n")
    elif damage == "link":
        (units / unit).unlink()
        (units / unit).write_text("foreign service\n")
    elif damage == "ledger":
        (control_dir / "module-recovery.json").write_text(
            '{"version":2,"resources":[],"unconfirmed_cleanup":["motion_receiver"]}'
        )
    elif damage == "ledger_missing":
        (control_dir / "module-recovery.json").unlink()
    elif damage == "socket":
        (control_dir / "service.sock").touch()
    else:
        (control_dir / (unit + ".previous")).write_text("unreviewed evidence")
    before = {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1
    assert before == {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}
    assert all(argv[:2] != ["systemctl", "daemon-reload"] for argv, _ in calls)


def test_upgrade_reload_failure_restores_old_files_without_restarting(control_dir, monkeypatch):
    import subprocess

    profile, unit, units, calls = owned_installation(control_dir, monkeypatch)
    from minimal_vehicle.database import Database

    Database(profile.database)
    old_database = profile.database.read_bytes()
    old_config = (control_dir / "config.json").read_bytes()
    old_unit = (units / unit).read_bytes()
    old_env = (control_dir / "agent.env").read_bytes()
    original = cli_owner.subprocess.run

    def fail_reload(argv, **kwargs):
        if argv == ["systemctl", "daemon-reload"]:
            raise subprocess.CalledProcessError(1, argv)
        return original(argv, **kwargs)

    monkeypatch.setattr(cli_owner.subprocess, "run", fail_reload)
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1
    assert (units / unit).read_bytes() == old_unit
    assert (control_dir / "agent.env").read_bytes() == old_env
    assert (control_dir / "config.json").read_bytes() == old_config
    assert profile.database.read_bytes() == old_database
    assert (control_dir / "config.json.previous").read_bytes() == old_config
    assert not (control_dir / "vehicle.db.previous").exists()
    assert (control_dir / (unit + ".previous")).read_bytes() == old_unit
    assert all("start" not in argv for argv, _ in calls)


@pytest.mark.parametrize(
    "case", [None, "no_receipt", "no_runtime", "held_lock", "unit", "asset", "reload"]
)
def test_actual_external_unit_upgrade_checks_live_ownership(control_dir, monkeypatch, case):
    import fcntl
    import os
    import shutil

    from vehicle_manager import deployment_upgrade

    profile, unit, _, calls = owned_installation(control_dir, monkeypatch)
    source = control_dir / "vehicle-data/vehicle.json"
    project = profile.project_dir
    (project / "deploy").mkdir()
    shutil.copy2(
        Path(__file__).resolve().parents[2] / "deploy/vehicle-supervise.py",
        project / "deploy/vehicle-supervise.py",
    )
    runtime = source.parent / ".runtime"
    lock = runtime / "owner.lock"
    if case != "no_runtime":
        runtime.mkdir(mode=0o700)
        lock.touch(mode=0o600)
        previous = {"run_id": "a" * 32, "groups": []}
        (runtime / "current.json").write_text(json.dumps(previous))
        if case != "no_receipt":
            (runtime / "stopped.json").write_text(json.dumps({**previous, "groups_exited": True}))
    old = deployment_upgrade.previous_service(
        profile, str(control_dir.stat().st_uid), container_root=None
    )
    (control_dir / unit).write_text(old)
    (control_dir / "agent.env").write_text(
        "# Managed by senior-robot minimal vehicle deployment\n"
        "PYTHONDONTWRITEBYTECODE=1\nPYTHONUNBUFFERED=1\n"
    )
    driving = source.parent / "vehicle.json.driving.json"
    vehicle = json.loads(source.read_bytes())
    driving.write_text(json.dumps({"version": 11, "driving": vehicle["driving"]}))
    values = json.loads((control_dir / "config.json").read_bytes())
    new_project = control_dir / "release-B"
    shutil.copytree(project, new_project)
    values["project_dir"] = str(new_project)
    values["previous_project_dir"] = str(project)
    values["cloud_url"] = "wss://retired.example/ws/agent"
    (control_dir / "config.json").write_text(json.dumps(values))
    descriptor = None
    if case == "held_lock":
        descriptor = os.open(lock, os.O_RDWR)
        fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
    elif case == "unit":
        (control_dir / unit).write_text(old + "# unknown change\n")
    elif case == "asset":
        values["lidar_overlay"] = values["minimal_vehicle_lidar_overlay"]
        (control_dir / "config.json").write_text(json.dumps(values))
    if case == "reload":
        import subprocess

        original = cli_owner.subprocess.run

        def fail_reload(argv, **kwargs):
            if argv == ["systemctl", "daemon-reload"]:
                raise subprocess.CalledProcessError(1, argv)
            return original(argv, **kwargs)

        monkeypatch.setattr(cli_owner.subprocess, "run", fail_reload)
    before = {
        p: (p.read_bytes(), p.stat().st_mtime_ns) for p in control_dir.rglob("*") if p.is_file()
    }
    try:
        result = cli.main(["deploy", "--control-dir", str(control_dir)])
    finally:
        if descriptor is not None:
            os.close(descriptor)
    if case == "reload":
        assert result == 1
        assert (control_dir / unit).read_text() == old
        assert json.loads((control_dir / "config.json").read_bytes()) == values
        assert not (control_dir / "vehicle.db").exists()
        assert not any("start" in argv for argv, _ in calls)
        return
    if case in {"held_lock", "unit", "asset"}:
        assert result == 1
        assert before == {
            p: (p.read_bytes(), p.stat().st_mtime_ns) for p in control_dir.rglob("*") if p.is_file()
        }
        assert not any(argv[:2] == ["systemctl", "daemon-reload"] for argv, _ in calls)
        return
    assert result == 0
    current = json.loads((control_dir / "config.json").read_bytes())
    assert current["cloud_url"] == vehicle["agent_url"]
    assert current["project_dir"] == str(new_project)
    assert "previous_project_dir" not in current
    assert str(project) not in (control_dir / unit).read_text()
    assert current["ros_setup"] == "/custom/ros/setup.bash"
    assert not any("minimal" in key or key == "agent_url" for key in current)
    for p in (source, driving, runtime / "current.json", runtime / "stopped.json"):
        if p in before:
            assert (p.read_bytes(), p.stat().st_mtime_ns) == before[p]
        else:
            assert not p.exists()
    # Simulate review/archive of durable rollback evidence, then redeploy in place.
    for p in control_dir.glob("*.previous"):
        p.unlink()
    driving.write_text(json.dumps({"version": 12, "driving": vehicle["driving"]}))
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 0
    assert not (control_dir / "vehicle.db").exists()


@pytest.mark.parametrize("container", [None, "ros2"])
@pytest.mark.parametrize("generation", ["combined", "external", "current"])
@pytest.mark.parametrize("damage", [None, "reload", "unit", "environment", "wrong_root"])
def test_release_a_to_b_exact_ownership_and_rollback(
    control_dir, monkeypatch, container, generation, damage
):
    """Exercise real files and shutdown receipts; no ROS/systemd/Docker service runs."""
    import shutil

    from vehicle_manager import deployment, deployment_upgrade, vehicle_runtime

    legacy = generation != "current"
    profile, unit, units, _ = owned_installation(control_dir, monkeypatch, legacy=legacy)
    project_a = profile.project_dir
    (project_a / "deploy").mkdir()
    shutil.copy2(
        Path(__file__).resolve().parents[2] / "deploy/vehicle-supervise.py",
        project_a / "deploy/vehicle-supervise.py",
    )
    project_b = control_dir / "release-B"
    shutil.copytree(project_a, project_b)
    # Docker's host and mounted control roots deliberately differ. Both release
    # paths are runtime paths; they must never be rewritten as host paths.
    host_root = Path("/host/senior-control") if container else control_dir
    config = control_dir / "config.json"
    values = json.loads(config.read_bytes())
    values.update(project_dir=str(project_b), previous_project_dir=str(project_a))
    if container:
        values["container"] = container
    config.write_text(json.dumps(values))
    profile = cli.load_profile(config, control_dir=host_root)
    old_profile = profile.model_copy(update={"project_dir": project_a})
    renderer = {
        "combined": deployment._legacy_render_service,
        "external": deployment_upgrade.previous_service,
        "current": deployment.render_service,
    }[generation]
    options = dict(container_root=control_dir, docker_executable="/test/host/docker")
    old_unit = renderer(old_profile, str(control_dir.stat().st_uid), **options)
    old_env = (
        deployment._legacy_environment(old_profile, control_dir)
        if generation == "combined"
        else "# Managed by senior-robot minimal vehicle deployment\n"
        "PYTHONDONTWRITEBYTECODE=1\nPYTHONUNBUFFERED=1\n"
        if generation == "external"
        else deployment.environment(old_profile, control_dir)
    )
    (control_dir / unit).write_text(old_unit)
    (control_dir / "agent.env").write_text(old_env)
    runtime = control_dir / ("vehicle-data/.runtime" if legacy else ".runtime")
    runtime.mkdir(mode=0o700, parents=True)
    (runtime / "owner.lock").touch(mode=0o600)
    receipt = {"run_id": "a" * 32, "groups": [], "groups_exited": True}
    for name in ("current.json", "stopped.json"):
        (runtime / name).write_text(json.dumps(receipt))
    if damage == "unit":
        # Even line ending conversion must fail byte-exact ownership checks.
        (control_dir / unit).write_bytes(old_unit.replace("\n", "\r\n").encode())
    elif damage == "environment":
        (control_dir / "agent.env").write_text(old_env + "OTHER_CONFIG=true\n")
    elif damage == "wrong_root":
        profile._previous_project_dir = control_dir / "unrelated-release"
    protected = {
        path: (path.read_bytes(), path.stat().st_uid, path.stat().st_mode)
        for path in control_dir.rglob("*")
        if path.is_file()
    }
    contents = deployment.render_service(profile, str(control_dir.stat().st_uid), **options)
    assert str(project_b) in contents and str(project_a) not in contents
    checked = []

    def confirm_stopped(require_legacy):
        checked.append(require_legacy)
        vehicle_runtime.stopped(
            deployment.runtime_profile(profile, control_dir), require_legacy=require_legacy
        )

    def install():
        return deployment.install_artifacts(
            control_dir,
            unit,
            deployment.environment(profile, control_dir),
            contents,
            install_once=cli._ports().install_once,
            profile=profile,
            runtime_root=control_dir,
            docker_executable="/test/host/docker",
            confirm_stopped=confirm_stopped,
        )

    if damage in {"unit", "environment", "wrong_root"}:
        with pytest.raises(ValueError, match="exact known owned deployment"):
            install()
        assert not checked
        assert protected == {
            path: (path.read_bytes(), path.stat().st_uid, path.stat().st_mode)
            for path in control_dir.rglob("*")
            if path.is_file()
        }
        return
    written = install()
    assert checked == [generation == "combined"]
    assert (units / unit).is_symlink() and (units / unit).resolve() == control_dir / unit
    assert (control_dir / (unit + ".previous")).read_bytes() == old_unit.encode()
    current = json.loads(config.read_bytes())
    assert current["project_dir"] == str(project_b)
    assert "previous_project_dir" not in current
    assert current["database"] == "vehicle.db"
    assert (control_dir / unit).read_text() == contents
    if damage == "reload":
        # Same transaction recovery used after a host daemon-reload failure.
        deployment.rollback_artifacts(written)
        for path, before in protected.items():
            assert (path.read_bytes(), path.stat().st_uid, path.stat().st_mode) == before
        assert not legacy or not (control_dir / "vehicle.db").exists()
        return
    # A subsequent ordinary deploy is independent of the temporary old root.
    for path in control_dir.glob("*.previous"):
        path.unlink()
    clean = cli.load_profile(config, control_dir=host_root)
    assert clean._previous_project_dir is None
    assert (
        deployment_upgrade.recognize(
            clean,
            control_dir,
            unit,
            deployment.environment(clean, control_dir),
            contents,
            control_dir,
            "/test/host/docker",
        )
        is False
    )


def test_relative_overlay_maps_with_docker_control_root(control_dir):
    from vehicle_manager import deployment

    config = configure(control_dir, lidar_overlay="vehicle-data/overlay")
    profile = cli.load_profile(config, control_dir=control_dir)
    mapped = Path("/container/control")
    runtime = deployment.runtime_profile(profile, mapped)
    assert runtime.lidar_overlay == mapped / "vehicle-data/overlay"
    unit = deployment.render_service(profile, "1000", container_root=mapped)
    assert f"--lidar-overlay {mapped}/vehicle-data/overlay" in unit
    assert str(profile.lidar_overlay) not in unit


@pytest.mark.parametrize("old_project", ["relative/release", 42, "/old\nrelease"])
def test_transient_previous_project_root_rejects_invalid_input(control_dir, old_project):
    config = configure(control_dir, previous_project_dir=old_project)
    with pytest.raises(ValueError, match="previous_project_dir"):
        cli.load_profile(config, control_dir=control_dir)


def test_redeploy_ignores_old_data_and_preserves_current_database(control_dir, monkeypatch):
    from minimal_vehicle.database import Database

    profile, _, _, _ = owned_installation(control_dir, monkeypatch)
    Database(profile.database)
    source = control_dir / "vehicle-data/vehicle.json.driving.json"
    source.write_text("{broken")
    before = profile.database.read_bytes()
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 0
    assert profile.database.read_bytes() == before
    assert source.read_text() == "{broken"


def test_absolute_database_config_is_normalized_in_deployment_transaction(control_dir, monkeypatch):
    _, _, _, _ = owned_installation(control_dir, monkeypatch, legacy=False)
    config = control_dir / "config.json"
    values = json.loads(config.read_bytes())
    values["database"] = str(control_dir / "existing.sqlite3")
    config.write_text(json.dumps(values))
    database = control_dir / "existing.sqlite3"
    database.write_bytes(b"database must not be changed by path normalization")
    before = config.read_bytes()
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 0
    assert json.loads(config.read_bytes())["database"] == "existing.sqlite3"
    assert (control_dir / "config.json.previous").read_bytes() == before
    assert database.read_bytes() == b"database must not be changed by path normalization"


def test_formal_imu_runtime_does_not_import_json_outside_deployment(control_dir):
    from minimal_vehicle.imu_calibrate import CaptureConfig

    config = configure(control_dir, odom_topic="/odom", imu_calibration={})
    old = control_dir / "config.json.imu-calibration.json"
    old.write_text("invalid legacy data must not be consumed on runtime startup")
    before = old.read_bytes()
    CaptureConfig.read(config).prepare_database()
    assert old.read_bytes() == before


@pytest.mark.parametrize("enabled,active", [("enabled", "inactive"), ("disabled", "active")])
def test_cli_takeover_refuses_installed_static_owner(control_dir, monkeypatch, enabled, active):
    from types import SimpleNamespace

    _, unit, _, _ = owned_installation(control_dir, monkeypatch)

    def effects(argv, **kwargs):
        if argv[:2] == ["systemctl", "is-enabled"]:
            return SimpleNamespace(returncode=0, stdout=enabled)
        if argv[:2] == ["systemctl", "show"]:
            return SimpleNamespace(
                returncode=0, stdout=f"ActiveState={active}\nMainPID=0\nControlPID=0"
            )
        if argv[0] == "/bin/bash":
            return SimpleNamespace(returncode=0)
        pytest.fail("unexpected host mutation")

    monkeypatch.setattr(cli_owner.subprocess, "run", effects)
    old = (control_dir / unit).read_bytes()
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1
    assert (control_dir / unit).read_bytes() == old


def test_missing_explicit_minimal_fields_never_falls_back_to_legacy(
    control_dir, monkeypatch, capsys
):
    path = configure(control_dir)
    values = json.loads(path.read_text())
    values.pop("lidar_overlay")
    path.write_text(json.dumps(values))
    monkeypatch.setattr(cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("external effect"))
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--dry-run"]) == 1
    assert "lidar_overlay" in capsys.readouterr().err
    assert not list(control_dir.glob("*.service"))


def test_minimal_status_does_not_trust_legacy_journal_or_ipc(control_dir, capsys):
    from vehicle_manager import vehicle_runtime

    path = configure(control_dir)
    profile = cli.load_profile(path, control_dir=control_dir)
    assert vehicle_runtime.status("test.service", profile, properties="ActiveState=active") == 0
    output = capsys.readouterr().out
    assert "Runtime: unverified" in output
    assert "Cloud: unverified" in output
    assert "ROS IPC: unavailable" in output


def test_docker_start_check_and_status_accept_five_exited_pids(control_dir, capsys):
    import shutil
    import subprocess
    import sys
    from io import StringIO

    from vehicle_manager import operator_actions

    project = control_dir / "project"
    (project / "deploy").mkdir(parents=True)
    script = Path(__file__).resolve().parents[2] / "deploy/vehicle-supervise.py"
    shutil.copy2(script, project / "deploy" / script.name)
    configure(control_dir, project_dir=str(project))
    runtime = control_dir / ".runtime"
    runtime.mkdir(mode=0o700)
    (runtime / "owner.lock").touch(mode=0o600)
    pids = []
    for _ in range(5):
        with subprocess.Popen([sys.executable, "-c", "pass"], start_new_session=True) as child:
            pids.append(child.pid)
    current = json.dumps({"run_id": "a" * 32, "groups": pids, "waiting_for": None})
    (runtime / "current.json").write_text(current)
    host_root = "/host/senior-control"
    request = {
        "action": "start-check",
        "host_root": host_root,
        "runtime_root": str(control_dir),
        "container": "ros2",
        "docker": "/test/host/docker",
        "inspection": {
            "State": {"Running": True},
            "Mounts": [
                {"Type": "bind", "Source": host_root, "Destination": str(control_dir), "RW": True}
            ],
        },
        "properties": "ActiveState=inactive",
    }

    def run_action():
        return operator_actions.docker_action(
            ports=cli._ports(), source=StringIO(json.dumps(request) + "\n")
        )

    assert run_action() == 0
    request.update(action="status", event=None)
    assert run_action() == 1  # The host service is inactive.
    assert "Runtime: stopped" in capsys.readouterr().out
    assert (runtime / "current.json").read_text() == current
    assert not (runtime / "stopped.json").exists()


def test_dry_run_existing_installation_is_entirely_read_only(control_dir, monkeypatch, capsys):
    _, _, _, _ = owned_installation(control_dir, monkeypatch)
    before = {
        path: (path.read_bytes(), path.stat().st_mtime_ns)
        for path in control_dir.rglob("*")
        if path.is_file()
    }
    monkeypatch.setattr(cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("external effect"))
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--dry-run"]) == 0
    assert before == {
        path: (path.read_bytes(), path.stat().st_mtime_ns)
        for path in control_dir.rglob("*")
        if path.is_file()
    }
    assert "private-token" not in capsys.readouterr().out


def test_docker_owned_upgrade_and_inode_fenced_rollback(control_dir, monkeypatch, capsys):
    from io import StringIO

    from vehicle_manager import deployment, operator_actions, vehicle_runtime
    from vehicle_manager.platform_ports import DockerOperatorPorts

    profile, unit, _, _ = owned_installation(control_dir, monkeypatch)
    profile = profile.model_copy(update={"container": "ros2"})
    old = deployment._legacy_render_service(
        profile,
        str(control_dir.stat().st_uid),
        container_root=control_dir,
        docker_executable="/test/host/docker",
        start_container=False,
    )
    (control_dir / unit).write_text(old)
    monkeypatch.setattr(vehicle_runtime, "check_environment", lambda _: None)
    runtime_ports = DockerOperatorPorts(
        runtime_profile=lambda _: profile,
        validate_runtime=lambda _: None,
        probe=lambda _: None,
        max_path=100,
    )
    request = {
        "action": "install",
        "host_root": str(control_dir),
        "runtime_root": str(control_dir),
        "container": "ros2",
        "docker": "/test/host/docker",
        "inspection": {
            "State": {"Running": True},
            "Mounts": [
                {
                    "Type": "bind",
                    "Source": str(control_dir),
                    "Destination": str(control_dir),
                    "RW": True,
                }
            ],
        },
        "properties": "ActiveState=inactive\nMainPID=0\nControlPID=0\nProjectLink=true",
    }
    before = profile.credentials.read_bytes()
    assert (
        operator_actions.docker_action(
            ports=cli._ports(),
            runtime_ports=runtime_ports,
            source=StringIO(json.dumps(request) + "\n"),
        )
        == 0
    )
    receipt = json.loads(capsys.readouterr().out)
    assert {entry["name"] for entry in receipt} == {unit, "agent.env", "config.json"}
    current = (control_dir / unit).read_text()
    assert (
        f"ExecStart=/test/host/docker exec --env-file {control_dir}/agent.env ros2 /bin/bash"
        in current
    )
    assert "ExecStartPre=" not in current and "Restart=on-failure" not in current
    assert "/deploy/vehicle-supervise.py stop --live-dir" in current
    assert profile.credentials.read_bytes() == before
    request.update(action="rollback", receipt=receipt)
    # Replacement changes the inode: rollback must not remove either current artifact.
    replacement = control_dir / "changed"
    replacement.write_text(current)
    replacement.replace(control_dir / unit)
    assert (
        operator_actions.docker_action(
            ports=cli._ports(),
            runtime_ports=runtime_ports,
            source=StringIO(json.dumps(request) + "\n"),
        )
        == 1
    )
    assert (control_dir / "agent.env").read_text() == deployment.environment(profile, control_dir)
    info = (control_dir / unit).stat()
    for entry in receipt:
        if entry["name"] == unit:
            entry.update(device=info.st_dev, inode=info.st_ino)
    assert (
        operator_actions.docker_action(
            ports=cli._ports(),
            runtime_ports=runtime_ports,
            source=StringIO(json.dumps(request) + "\n"),
        )
        == 0
    )
    assert (control_dir / unit).read_text() == old
    assert profile.credentials.read_bytes() == before


@pytest.mark.parametrize("stale", [None, "service.sock", "module-recovery.json"])
def test_native_start_and_stop_use_owned_unit_without_stale_runtime_gates(
    control_dir, monkeypatch, stale
):
    from vehicle_manager import deployment

    profile, unit, units, calls = owned_installation(control_dir, monkeypatch, legacy=False)
    config = control_dir / "config.json"
    values = json.loads(config.read_bytes())
    values["previous_project_dir"] = "/retired/must-not-execute"
    config.write_text(json.dumps(values))
    profile = cli.load_profile(config, control_dir=control_dir)
    (control_dir / unit).write_text(
        deployment.render_service(profile, str(control_dir.stat().st_uid), container_root=None)
    )
    (control_dir / "module-recovery.json").unlink()
    if stale:
        (control_dir / stale).write_text("left behind by old runtime")
    assert cli.main(["start", "--control-dir", str(control_dir)]) == 0
    assert any(argv == ["systemctl", "start", unit] for argv, _ in calls)
    assert cli.main(["stop", "--control-dir", str(control_dir)]) == 0
    assert any(
        argv == ["systemctl", "stop", unit] and options["timeout"] == 60 for argv, options in calls
    )
    if stale:
        assert (control_dir / stale).read_text() == "left behind by old runtime"
    # Foreign direct installation is never started merely because its text matches.
    text = (units / unit).read_text()
    (units / unit).unlink()
    (units / unit).write_text(text)
    calls.clear()
    assert cli.main(["start", "--control-dir", str(control_dir)]) == 1
    assert not any(argv == ["systemctl", "start", unit] for argv, _ in calls)


@pytest.mark.parametrize("command", ["deploy", "start", "stop", "status", "log-route", "doctor"])
@pytest.mark.parametrize("filename", ["real.json", "config.json"])
def test_explicit_real_profile_is_rejected_without_effects(
    control_dir, monkeypatch, capsys, command, filename
):
    from vehicle_manager import operator_actions

    source = configure(control_dir)
    values = json.loads(source.read_text())
    values["credentials"] = str(control_dir / "device.json")
    selected = control_dir / filename
    selected.write_text(json.dumps(values))
    before = {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}
    monkeypatch.setattr(cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("external effect"))
    monkeypatch.setattr(cli, "_deploy", lambda *a, **k: pytest.fail("deployment fallback"))
    monkeypatch.setattr(cli, "_doctor", lambda *a: pytest.fail("doctor fallback"))
    assert (
        operator_actions.main(
            [command, "profile", str(selected), "true", "true", "", ""], ports=cli._ports()
        )
        == 1
    )
    assert "require --control-dir" in capsys.readouterr().err
    assert before == {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}


@pytest.mark.parametrize("old_state,enabled", [("active", "disabled"), ("inactive", "enabled")])
@pytest.mark.parametrize("suffix", ["legacy-profile", "0123456789abcdef"])
def test_control_directory_takeover_refuses_retired_profile_unit(
    control_dir, monkeypatch, old_state, enabled, suffix
):
    from types import SimpleNamespace

    _, unit, units, calls = owned_installation(control_dir, monkeypatch)
    retired = f"senior-agent-{suffix}.service"
    (units / retired).write_text("unrecognized old service; manual handover required")
    original = cli_owner.subprocess.run

    def effects(argv, **kwargs):
        if argv[-1] == retired:
            if argv[1] == "is-enabled":
                return SimpleNamespace(returncode=0, stdout=enabled)
            return SimpleNamespace(
                returncode=0, stdout=f"ActiveState={old_state}\nMainPID=0\nControlPID=0"
            )
        return original(argv, **kwargs)

    monkeypatch.setattr(cli_owner.subprocess, "run", effects)
    before = (control_dir / unit).read_bytes()
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1
    assert (control_dir / unit).read_bytes() == before
    assert not any(argv[:2] == ["systemctl", "daemon-reload"] for argv, _ in calls)
    assert (units / retired).read_text().startswith("unrecognized old service")


@pytest.mark.parametrize(
    "invalid", ["identity", "driving", "sectors", "domain", "overlay", "native"]
)
def test_preview_rejects_invalid_existing_vehicle_without_guessing_values(
    control_dir, monkeypatch, invalid
):
    selected = configure(control_dir)
    profile = cli.load_profile(selected, control_dir=control_dir)
    config = control_dir / "config.json"
    values = json.loads(config.read_text())
    if invalid == "identity":
        values["robot_id"] = "another-vehicle"
    elif invalid == "driving":
        values["driving"].pop("reverse_linear_mps")
    elif invalid == "sectors":
        values["scan_sectors"]["front_half_angle_rad"] = 0
    elif invalid == "domain":
        values["ros_domain"] = 233
    elif invalid == "native":
        (config.parent / "maps").mkdir()
        values["mapping"] = {
            "storage_path": "maps",
            "map_frame": "fixture_map",
            "odom_frame": "fixture_odom",
            "base_frame": "fixture_base",
            "native_executable": "ambiguous-relative-executable",
        }
    else:
        (profile.lidar_overlay / "live-n10plus.yaml").unlink()
    config.write_text(json.dumps(values))
    before = {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}
    monkeypatch.setattr(cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("external effect"))
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--dry-run"]) == 1
    assert before == {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}
