"""Exercise the container wrapper with real child processes and local sockets."""

import asyncio
import json
import os
import signal
import subprocess
import sys
import tempfile
from pathlib import Path

import pytest

from vehicle_core.ipc import IpcClient

_PUBLISH_MODULE_STATUS = """
async def publish_module_status(client, root):
    if (root / 'request-module-status').exists() and not (root / 'module-status.json').exists():
        import json
        reply = await client.request('module.status')
        pending = root / 'module-status.pending'
        pending.write_text(json.dumps(reply))
        pending.replace(root / 'module-status.json')
"""


async def read_agent_module_status(root, task):
    # The service accepts module.status only from its current management Agent.
    (root / "request-module-status").touch()
    path = root / "module-status.json"
    for _ in range(200):
        assert not task.done()
        if path.exists():
            reply = json.loads(path.read_text())
            assert reply["ok"], reply
            return {row["module_id"]: row for row in reply["data"]["modules"]}
        await asyncio.sleep(0.01)
    pytest.fail("management Agent did not publish module status")


@pytest.fixture
def service_root():
    with tempfile.TemporaryDirectory(prefix="senior-service-") as directory:
        yield Path(directory).resolve()


async def wait_for_socket(root, task):
    for _ in range(200):
        if task.done():
            await task
            pytest.fail("service exited before readiness")
        if (root / "service.sock").exists():
            return
        await asyncio.sleep(0.01)
    pytest.fail("service did not become ready")


async def test_control_stop_reaps_owned_child_and_preserves_data(service_root):
    from senior_robot.service_runtime import supervise

    marker = service_root / "agent.db"
    marker.write_text("existing database")
    child = service_root / "child.py"
    child.write_text("import time\ntime.sleep(60)\n")
    task = asyncio.create_task(
        supervise(service_root, [sys.executable, str(child)], dict(os.environ))
    )
    try:
        await wait_for_socket(service_root, task)
        client = IpcClient(service_root / "service.sock")
        try:
            assert (await client.request("status"))["running"] is True
            assert (await client.request("stop"))["ok"] is True
        finally:
            await client.close()
        assert await asyncio.wait_for(task, 5) == 0
        assert not (service_root / "service.sock").exists()
        assert marker.read_text() == "existing database"
    finally:
        if not task.done():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)


@pytest.mark.skipif(sys.platform != "linux", reason="requires real Linux /proc birth proofs")
@pytest.mark.parametrize("boundary", ["motion", "camera"])
async def test_discovered_reaped_child_keeps_service_owner_and_observer(
    service_root, monkeypatch, boundary
):
    """A second getpgid after discovery must not turn a completed helper into a fault."""
    import socket

    import senior_robot.service_runtime as helper

    from vehicle_core.owned_processes import OwnedProcesses, identity

    profile = legacy_helper_profile(service_root)
    monkeypatch.setenv(
        "PYTHONPATH",
        os.pathsep.join(
            str(Path(path).resolve()) for path in (".", "contracts/src", "senior_control/src")
        ),
    )
    # The parent, not pytest, releases and reaps its helper. The socket reply
    # places disappearance strictly between real discovery and registration.
    owner_code = """
import os, signal, socket, subprocess, sys, time
from pathlib import Path
root, name, target = Path(sys.argv[1]), sys.argv[2], sys.argv[3]
children = []
def stop(number, frame):
    raise SystemExit(0)
signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
with (root / (name + '-starts')).open('a') as output:
    output.write(str(os.getpid()) + '\\n')
try:
    if name == target:
        with socket.socket(socket.AF_UNIX) as listener:
            listener.bind(str(root / 'reap.sock'))
            listener.listen(1)
            if name == 'camera':
                deadline = time.monotonic() + 5
                while not (root / 'lease-ready').exists():
                    assert time.monotonic() < deadline, 'camera phase: waiting for lease-ready'
                    time.sleep(0.01)
            child = subprocess.Popen(
                [sys.executable, '-c', 'import sys; sys.stdin.buffer.read(1)'],
                stdin=subprocess.PIPE,
            )
            children.append(child)
            (root / 'short-pid.pending').write_text(str(child.pid))
            (root / 'short-pid.pending').replace(root / 'short-pid')
            connection, _ = listener.accept()
            with connection:
                assert connection.recv(1) == b'1'
                child.stdin.write(b'1')
                child.stdin.close()
                assert child.wait(timeout=5) == 0
                if name == 'camera':
                    second = subprocess.Popen(
                        [sys.executable, '-c', 'import time; time.sleep(60)']
                    )
                    children.append(second)
                    (root / 'second-pid.pending').write_text(str(second.pid))
                    (root / 'second-pid.pending').replace(root / 'second-pid')
                connection.sendall(b'0')
    while True:
        time.sleep(1)
finally:
    for child in children:
        if child.poll() is None:
            child.terminate()
        child.wait(timeout=5)
"""
    agent_code = (
        _PUBLISH_MODULE_STATUS
        + """
import asyncio, os, sys
from pathlib import Path
from vehicle_core.ipc import IpcClient
root, target = Path(sys.argv[1]), sys.argv[2]
with (root / 'agent-starts').open('a') as output:
    output.write(str(os.getpid()) + '\\n')
async def main():
    client = IpcClient(root / 'service.sock')
    try:
        if target == 'camera':
            print('camera phase: initial acquire', file=sys.stderr, flush=True)
            assert (await client.request('camera.acquire', token='short-child'))['ok']
            print('camera phase: initial renew', file=sys.stderr, flush=True)
            assert (await client.request('camera.renew', token='short-child'))['ok'], (
                'camera phase: initial renew'
            )
            # No IPC is in flight when the owner may create the barrier child.
            (root / 'lease-ready.pending').write_text('ready')
            (root / 'lease-ready.pending').replace(root / 'lease-ready')
            deadline = asyncio.get_running_loop().time() + 10
            while not (root / 'resume-renew').exists():
                assert asyncio.get_running_loop().time() < deadline, (
                    'camera phase: waiting for resume-renew'
                )
                await asyncio.sleep(0.01)
            print('camera phase: resume renew', file=sys.stderr, flush=True)
            assert (await client.request('camera.renew', token='short-child'))['ok'], 'resume renew'
            (root / 'renew-resumed.pending').write_text('renewed')
            (root / 'renew-resumed.pending').replace(root / 'renew-resumed')
            print('camera phase: periodic renew', file=sys.stderr, flush=True)
        while True:
            await asyncio.sleep(0.5)
            if target == 'camera':
                assert (await client.request('camera.renew', token='short-child'))['ok']
            await publish_module_status(client, root)
    finally:
        await client.close()
asyncio.run(main())
"""
    )

    def command(name):
        return [sys.executable, "-c", owner_code, str(service_root), name, boundary]

    discovered = []
    real_discover = OwnedProcesses.discover

    def discover_then_reap(tree):
        complete = real_discover(tree)
        lease = "motion_stack" if boundary == "motion" else "camera:capture"
        marker = service_root / "short-pid"
        if tree.lease != lease or discovered or not marker.exists():
            return complete
        pid = int(marker.read_text())
        proof = next((row for row in tree.members.values() if row.pid == pid), None)
        if proof is None:
            return complete
        assert proof.parent == tree.root.pid
        discovered.append(proof)
        with socket.socket(socket.AF_UNIX) as channel:
            channel.settimeout(5)
            channel.connect(str(service_root / "reap.sock"))
            channel.sendall(b"1")
            assert channel.recv(1) == b"0"
        with pytest.raises(FileNotFoundError):
            identity(pid)
        return complete

    async def ready(*args):
        return None

    async def video_environment(profile, environment):
        return environment

    monkeypatch.setattr(OwnedProcesses, "discover", discover_then_reap)
    monkeypatch.setattr(helper, "_motion_command", lambda *_: command("motion"))
    monkeypatch.setattr(helper, "_adapter_command", lambda *_: command("adapter"))
    monkeypatch.setattr(helper, "_ros_launch_command", lambda *_: command("camera"))
    monkeypatch.setattr(helper, "_wait_for_adapter", ready)
    monkeypatch.setattr(helper, "_video_environment", video_environment)
    task = asyncio.create_task(
        helper.supervise(
            service_root,
            [sys.executable, "-c", agent_code, str(service_root), boundary],
            dict(os.environ),
            profile=profile,
        )
    )
    try:
        await wait_for_socket(service_root, task)
        module = "motion_stack" if boundary == "motion" else "camera_capture"
        ledger_path = service_root / "module-recovery.json"
        for _ in range(500):
            assert not task.done()
            ledger = json.loads(ledger_path.read_text())
            rows = [row for row in ledger["resources"] if row["module_id"] == module]
            short_registered = discovered and any(
                (row["pid"], row["birth"], row["uid"], row["group"])
                == (discovered[0].pid, discovered[0].birth, discovered[0].uid, discovered[0].group)
                for row in rows
            )
            second = service_root / "second-pid"
            if short_registered and (
                boundary == "motion"
                or (second.exists() and any(row["pid"] == int(second.read_text()) for row in rows))
            ):
                break
            await asyncio.sleep(0.01)
        else:
            pytest.fail("observer did not register the reaped helper and subsequent descendant")
        if boundary == "camera":
            # Resume only after both real ledger registrations; keep the original
            # lease and IPC deadlines, including the first post-barrier renew.
            (service_root / "resume-renew.pending").write_text("resume")
            (service_root / "resume-renew.pending").replace(service_root / "resume-renew")
            deadline = asyncio.get_running_loop().time() + 5
            while not (service_root / "renew-resumed").exists():
                assert not task.done(), "camera phase: service exited before renew-resumed"
                assert asyncio.get_running_loop().time() < deadline, (
                    "camera phase: waiting for real post-barrier renew ACK"
                )
                await asyncio.sleep(0.01)
        # Cross the existing retry backoff as well as multiple discovery cycles.
        await asyncio.sleep(2.2)
        names = ["agent", "motion", "adapter"] + (["camera"] if boundary == "camera" else [])
        owners = []
        for name in names:
            starts = (service_root / (name + "-starts")).read_text().splitlines()
            assert len(starts) == 1, f"{name} restarted after an auxiliary child completed"
            owners.append(identity(int(starts[0])))
        ledger = json.loads(ledger_path.read_text())
        assert (
            sum(
                row["module_id"] == module
                and row["pid"] == discovered[0].pid
                and row["birth"] == discovered[0].birth
                for row in ledger["resources"]
            )
            == 1
        )
        states = await read_agent_module_status(service_root, task)
        for target in ("motion_stack", "adapter", module):
            state = states[target]
            assert state["owner_epoch"] == 1 and state["retries_used"] == 0
        client = IpcClient(service_root / "service.sock")
        try:
            assert (await client.request("status"))["running"] is True
            assert (await client.request("stop"))["ok"] is True
        finally:
            await client.close()
        assert await asyncio.wait_for(task, 20) == 0
        for proof in owners:
            with pytest.raises(FileNotFoundError):
                identity(proof.pid)
        if boundary == "camera":
            with pytest.raises(FileNotFoundError):
                identity(int((service_root / "second-pid").read_text()))
        assert json.loads(ledger_path.read_text())["resources"] == []
    finally:
        if not task.done():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)


async def test_child_failure_propagates_and_socket_is_removed(service_root):
    from senior_robot.service_runtime import supervise

    result = await supervise(
        service_root, [sys.executable, "-c", "raise SystemExit(78)"], dict(os.environ)
    )
    assert result == 78
    assert not (service_root / "service.sock").exists()


async def test_second_owner_cannot_replace_running_control_socket(service_root):
    from senior_robot.service_runtime import supervise

    task = asyncio.create_task(
        supervise(
            service_root, [sys.executable, "-c", "import time; time.sleep(60)"], dict(os.environ)
        )
    )
    try:
        await wait_for_socket(service_root, task)
        with pytest.raises(BlockingIOError):
            await supervise(
                service_root, [sys.executable, "-c", "raise SystemExit(0)"], dict(os.environ)
            )
        client = IpcClient(service_root / "service.sock")
        try:
            assert (await client.request("stop"))["ok"] is True
        finally:
            await client.close()
        assert await asyncio.wait_for(task, 5) == 0
    finally:
        if not task.done():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)


def legacy_helper_profile(root):
    from vehicle_manager.profile import VehicleProfile

    setup = root / "setup.bash"
    setup.write_text("")
    credentials = root / "device.json"
    credentials.write_text('{"robot_id":"robot-a","device_token":"private-token"}')
    credentials.chmod(0o600)
    # //Compatible: these helpers consume a runtime profile, not the new deployment JSON.
    return VehicleProfile(
        kind="real",
        credentials=credentials,
        control_dir=root,
        database=root / "agent.db",
        socket=root / "agent.sock",
        ros_setup=setup,
        vendor_ros_setup=setup,
        motion_profile=Path("config/hardware-motion.json").resolve(),
        safety_parameters=Path("config/hardware-safety.yaml").resolve(),
    )


def test_adapter_command_sources_runtime_overlay_without_motion_launch(service_root):
    from senior_robot.platform_runtime import _adapter_command

    profile = legacy_helper_profile(service_root)
    command = _adapter_command(profile, "robot-a")
    assert 'source "$1"' in command[2]
    assert str(profile.ros_setup) in command
    assert "from senior_robot.agent_adapter import main; main()" in command
    assert "ipc_replace_existing_socket:=false" in command
    assert "robot_id:=robot-a" in command
    assert not (service_root / "estop-state.json").exists()
    assert "launch" not in command

    # Active SLAM supplies the reference later; controller parameters still launch now.
    from senior_robot.real_runtime import validate_navigation

    parameters = service_root / "navigation.yaml"
    parameters.write_text(
        "controller_server:\n  ros__parameters:\n    use_sim_time: false\n"
        "planner_server:\n  ros__parameters:\n    use_sim_time: false\n"
        "bt_navigator:\n  ros__parameters:\n    use_sim_time: false\n"
    )
    validate_navigation(None, parameters)
    live = profile.model_copy(update={"navigation_parameters": parameters})
    command = _adapter_command(live, "robot-a")
    assert f"navigation_controller_params:={parameters}" in command
    assert not any(item.startswith("hardware_navigation_reference:=") for item in command)


def test_motion_launch_uses_project_python_for_env_shebang(service_root):
    from senior_robot.platform_runtime import _motion_command

    profile = legacy_helper_profile(service_root)
    system_bin = service_root / "system-bin"
    system_bin.mkdir()
    system_python = system_bin / "python3"
    system_python.write_text("#!/bin/sh\nexit 73\n")
    system_python.chmod(0o700)
    profile.ros_setup.write_text(f'export PATH="{system_bin}:$PATH"\n')

    ros2cli = service_root / "ros2cli"
    ros2cli.mkdir()
    (ros2cli / "__init__.py").touch()
    (ros2cli / "cli.py").write_text(
        "import os, subprocess\n"
        "def main():\n"
        "    return subprocess.call([os.environ['SENIOR_TEST_NODE']])\n"
    )
    node = service_root / "safety_node"
    node.write_text("#!/usr/bin/env python3\nimport sys\nprint(sys.executable)\n")
    node.chmod(0o700)

    result = subprocess.run(
        _motion_command(profile, "robot-a"),
        env={**os.environ, "PYTHONPATH": str(service_root), "SENIOR_TEST_NODE": str(node)},
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode == 0, result.stderr
    assert Path(result.stdout.strip()).parent == Path(sys.executable).parent


async def test_active_or_unrecognized_socket_is_never_replaced(service_root):
    import socket

    from vehicle_core.ipc import _prepare_socket, _record

    path = service_root / "agent.sock"
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
        listener.bind(str(path))
        listener.listen()
        _record(path)
        identity = path.stat().st_ino
        with pytest.raises(ValueError, match="active"):
            await _prepare_socket(path)
        assert path.stat().st_ino == identity
    path.with_suffix(".owner.json").unlink()
    with pytest.raises(ValueError, match="unrecognized"):
        await _prepare_socket(path)
    assert path.stat().st_ino == identity
    _record(path)
    await _prepare_socket(path)
    assert not path.exists()


@pytest.mark.parametrize(
    ("reply", "error"),
    [({"ok": True, "ros_domain": 18}, "domain mismatch"), ({"ok": False}, "identity mismatch")],
)
async def test_identity_or_domain_mismatch_prevents_agent_readiness(
    service_root, monkeypatch, reply, error
):
    from types import SimpleNamespace

    import senior_robot.service_runtime as helper

    class Client:
        def __init__(self, *args, **kwargs):
            pass

        async def exchange(self, request):
            return {"v": 1, **reply}

        async def close(self):
            pass

    monkeypatch.setattr(helper, "IpcClient", Client)
    with pytest.raises(ValueError, match=error):
        await helper._wait_for_adapter(
            service_root / "agent.sock",
            "robot-a",
            17,
            SimpleNamespace(returncode=None),
            asyncio.Event(),
        )


def test_runtime_profile_maps_explicit_host_paths_without_host_ros(service_root):
    from vehicle_manager.service import _runtime_profile

    (service_root / "config.json").write_text(
        json.dumps(
            {
                "kind": "real",
                "project_dir": "/container/project",
                "control_dir": "/host/control",
                "credentials": "/host/control/device.json",
                "database": "/host/control/agent.db",
            }
        )
    )
    profile = _runtime_profile(service_root)
    assert profile.credentials == service_root / "device.json"
    assert profile.database == service_root / "agent.db"
    assert profile.ros_setup == Path("/container/project/ros2/install/setup.bash")
    assert profile.ros_domain is None


async def test_matching_robot_id_does_not_establish_process_ownership(service_root):
    import socket

    from senior_robot.service_runtime import _verify_adapter_peer

    if not hasattr(socket, "SO_PEERCRED"):
        pytest.skip("Linux Unix peer credentials required")
    path = service_root / "agent.sock"
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
        listener.bind(str(path))
        listener.listen()
        with pytest.raises(ValueError, match="another process"):
            await _verify_adapter_peer(path, os.getpid() + 1)
        assert path.exists()
        assert not path.with_suffix(".owner.json").exists()


@pytest.mark.skipif(sys.platform != "linux", reason="requires real Linux Unix peer credentials")
async def test_camera_leaf_recovers_without_restarting_helper_owners(service_root, monkeypatch):
    """Real helper/children; only ROS sourcing and readiness are substituted."""
    import senior_robot.service_runtime as helper

    profile = legacy_helper_profile(service_root)
    monkeypatch.setenv("PYTHONPATH", str(Path.cwd()))
    sleeper = """
import json, os, sys, time
from pathlib import Path
Path(sys.argv[1]).write_text(json.dumps([os.getpid(), os.environ['SENIOR_STARTUP_LEARNING_CLAIM']]))
time.sleep(60)
"""

    agent = (
        _PUBLISH_MODULE_STATUS
        + """
import asyncio, json, os, sys
from pathlib import Path
from vehicle_core.ipc import IpcClient
root = Path(sys.argv[1])
(root / 'agent').write_text(json.dumps([os.getpid(), os.environ['SENIOR_STARTUP_LEARNING_CLAIM']]))
async def main():
    client = IpcClient(root / 'service.sock')
    try:
        reply = await client.request('camera.acquire', token='recovery-test')
        (root / 'camera-acquire.json').write_text(json.dumps(reply))
        if not reply['ok']:
            raise RuntimeError(reply)
        while True:
            await asyncio.sleep(1)
            assert (await client.request('camera.renew', token='recovery-test'))['ok']
            await publish_module_status(client, root)
    finally:
        await client.close()
asyncio.run(main())
"""
    )

    def child(name):
        code = agent if name == "agent" else sleeper
        path = service_root if name == "agent" else service_root / name
        return [sys.executable, "-c", code, str(path)]

    camera = """
import json, os, resource, signal, sys, time
from pathlib import Path
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
root = Path(sys.argv[1])
record = [os.getpid(), os.environ['SENIOR_STARTUP_LEARNING_CLAIM'], time.monotonic()]
with (root / 'camera-attempts').open('a') as file:
    file.write(json.dumps(record) + '\\n')
if len((root / 'camera-attempts').read_text().splitlines()) == 1:
    os.kill(os.getpid(), signal.SIGSEGV)
# The recovered leaf remains healthy until the owner shuts it down.
time.sleep(60)
"""
    launcher = """
import json, os, shlex, subprocess, sys
from pathlib import Path
root = Path(sys.argv[1])
with (root / 'launch-attempts').open('a') as file:
    file.write(str(os.getpid()) + '\\n')
options = dict(argument.split(':=', 1) for argument in sys.argv[2:])
prefix = shlex.split(options['launch-prefix'])
raise SystemExit(subprocess.call([*prefix, sys.executable, '-c', LEAF_CODE, str(root)]))
""".replace("LEAF_CODE", repr(camera))
    launch_arguments = []

    def launch_command(profile, robot_id, package, filename, *arguments):
        assert (package, filename) == ("senior_robot", "camera_demand.launch.py")
        launch_arguments.extend(arguments)
        return [sys.executable, "-c", launcher, str(service_root), *arguments]

    async def video_environment(profile, environment):
        return environment

    async def ready(*args):
        # Only adapter readiness is substituted. The real Agent helper itself
        # acquires the camera lease; the pytest parent is not that provider.
        for _ in range(200):
            if (service_root / "adapter").exists():
                return None
            await asyncio.sleep(0.01)
        pytest.fail("adapter fixture did not start")

    monkeypatch.setattr(helper, "_motion_command", lambda *_: child("motion"))
    monkeypatch.setattr(helper, "_adapter_command", lambda *_: child("adapter"))
    monkeypatch.setattr(helper, "_ros_launch_command", launch_command)
    monkeypatch.setattr(helper, "_video_environment", video_environment)
    monkeypatch.setattr(helper, "_wait_for_adapter", ready)
    task = asyncio.create_task(
        helper.supervise(service_root, child("agent"), dict(os.environ), profile=profile)
    )
    try:
        await wait_for_socket(service_root, task)
        for _ in range(500):
            assert not task.done()
            acquisition = service_root / "camera-acquire.json"
            if acquisition.exists():
                reply = json.loads(acquisition.read_text())
                assert reply["ok"] is True, reply
                break
            await asyncio.sleep(0.01)
        else:
            pytest.fail("management Agent did not acquire camera demand")
        for _ in range(500):
            assert not task.done()
            path = service_root / "camera-attempts"
            attempts = (
                [json.loads(line) for line in path.read_text().splitlines()]
                if path.exists()
                else []
            )
            if len(attempts) >= 2:
                break
            await asyncio.sleep(0.02)
        else:
            pytest.fail("abnormal camera leaf did not recover")
        assert len(attempts) == 2
        assert attempts[0][0] != attempts[1][0]
        assert attempts[1][2] - attempts[0][2] >= 2
        owners = [
            json.loads((service_root / name).read_text()) for name in ("agent", "motion", "adapter")
        ]
        assert all(owner[1] == attempts[0][1] == attempts[1][1] for owner in owners)
        for pid, _ in owners:
            os.kill(pid, 0)
        assert any(argument.startswith("launch-prefix:=") for argument in launch_arguments)
        assert (
            "launch-prefix-filter:=^(?:astra_camera_node|usb_cam_node_exe|republish|camera_rate_limit)$"
            in launch_arguments
        )
        await asyncio.sleep(2.1)
        assert len(path.read_text().splitlines()) == 2
        # Managed leaves have no nested retry owner: CameraDemand replaces the
        # failed capture tree once; service/Agent/motion/adapter owners stay put.
        assert len((service_root / "launch-attempts").read_text().splitlines()) == 2
        state = (await read_agent_module_status(service_root, task))["camera_capture"]
        assert state["owner_epoch"] == 2 and state["retries_used"] == 1
        assert not task.done()
        client = IpcClient(service_root / "service.sock")
        try:
            assert (await client.request("stop"))["ok"] is True
        finally:
            await client.close()
        # Camera group cleanup has a 10s budget; include the other fixture owners.
        assert await asyncio.wait_for(task, 20) == 0
        for pid, _ in owners:
            with pytest.raises(ProcessLookupError):
                os.kill(pid, signal.SIGCONT)
    finally:
        if not task.done():
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
