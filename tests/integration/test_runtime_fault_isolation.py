"""Real Agent composition/log service; only OS children and remote sockets are fixtures."""

import ast
import asyncio
import json
import os
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from agent_fakes import FakeConnector, FakeLink, until
from senior_contracts.snapshot import ModuleFault
from vehicle_manager.agent import production as composition
from vehicle_manager.agent.pairing import Credentials
from vehicle_manager.agent.production_bindings import AgentLogConnection
from vehicle_manager.agent.runtime_bindings import Agent

from vehicle_core.ipc import IpcClient
from vehicle_core.lifecycle_events import READ_FD, LifecycleEvents, report_ros_exit


class LogSocket:
    def __init__(self):
        self.requests = asyncio.Queue()
        self.replies = asyncio.Queue()

    def __aiter__(self):
        return self

    async def __anext__(self):
        return await self.requests.get()

    async def send(self, raw):
        await self.replies.put(json.loads(raw))


class Child:
    def __init__(self, name, runner=None):
        self.name, self.runner = name, runner
        self.agent = None
        self.returncode = None
        self.done = asyncio.Event()
        self.pid = 900001
        self.stopped = False
        if runner:
            runner.add_done_callback(self._finished)

    def _finished(self, task):
        if task.cancelled():
            self.exit(0)
        else:
            self.exit(1 if task.exception() is not None else task.result())

    def install_agent(self, agent):
        assert self.agent is None
        self.agent = agent
        if self.stopped:
            agent.request_shutdown()

    async def wait(self):
        await self.done.wait()
        return self.returncode

    def exit(self, code):
        self.returncode = code
        self.done.set()

    def terminate(self):
        self.stopped = True
        if self.agent is not None:
            self.agent.request_shutdown()
        elif self.runner is None:
            self.exit(0)
        # A running bootstrap remembers stopped; install_agent consumes it.

    def send_signal(self, _signum):
        self.terminate()

    def kill(self):
        self.terminate()


class FixtureProcesses:
    """One simulated OS boundary, never a claim of Linux kernel validation.

    Fake children, birth proofs, bootstrap release, owned stop and the service
    peer all refer to this registry. The real ledger/Agent/IPC remain in use.
    """

    def __init__(self):
        self.children = {}
        self.proofs = {}
        self.resources = {}

    def add(self, child):
        from vehicle_core.owned_processes import ProcessIdentity

        child.pid = 900001 + len(self.children)
        child.released = False
        self.children[child.pid] = child
        self.proofs[child.pid] = ProcessIdentity(
            child.pid, child.pid + 1000000, os.getpid(), os.getuid(), group=child.pid
        )
        return child

    def identity(self, pid):
        if pid not in self.children or self.children[pid].returncode is not None:
            raise FileNotFoundError(pid)
        return self.proofs[pid]

    def group_active(self, group):
        assert group in self.children, "unknown fixture group"
        return self.children[group].returncode is None

    async def registered_spawn(self, command, environment, *, module, registrar, pass_fds=()):
        child = await asyncio.create_subprocess_exec(
            *command, env=environment, start_new_session=True, pass_fds=pass_fds
        )
        proof = self.identity(child.pid)
        assert not child.released
        await asyncio.to_thread(
            registrar.register_resource, module, proof.pid, proof.birth, proof.uid, proof.group
        )
        assert any(
            row.pid == proof.pid
            and row.birth == proof.birth
            and row.service_run_id == registrar.run_id
            for row in registrar.resources_for((module,))
        )
        self.resources[child.pid] = (module, registrar.run_id)
        child.released = True  # Simulated exec can start only after durable registration.
        return child

    def owned(self, root, *, run_id, lease):
        assert self.proofs[root.pid] == root
        assert self.resources[root.pid][1] == run_id
        registry = self

        class Tree:
            def __init__(self):
                self.members = {root.pid: root}

            def discover(self):
                assert registry.proofs[root.pid] == root

            def include(self, pid, birth, uid):
                proof = registry.proofs[pid]
                assert (proof.birth, proof.uid) == (birth, uid)
                assert registry.resources[pid][1] == run_id
                self.members[pid] = proof

            async def stop(self):
                for proof in self.members.values():
                    assert registry.proofs[proof.pid] == proof
                    child = registry.children[proof.pid]
                    child.terminate()
                    await child.wait()

        return Tree()


async def test_agent_child_early_stop_is_consumed_on_install_and_joined():
    installed = asyncio.Event()
    stop = asyncio.Event()
    calls = []

    async def bootstrap():
        await installed.wait()
        child.install_agent(
            SimpleNamespace(request_shutdown=lambda: (calls.append("stop"), stop.set()))
        )
        await stop.wait()
        return 0

    startup = asyncio.create_task(bootstrap())
    child = Child("agent", startup)
    child.terminate()  # Before the Agent installation hook, with no agents[0].
    assert child.stopped and not startup.done()
    installed.set()
    assert await startup == 0
    await child.wait()
    assert calls == ["stop"] and child.returncode == 0


@pytest.mark.parametrize(
    ("kind", "failure"),
    [
        (kind, failure)
        for kind in ("real", "simulation")
        for failure in ("spawn", "identity", "exit", "agent_exit")
    ]
    + [("real", "adapter_exit")],
)
async def test_supervise_local_fault_keeps_actual_agent_and_log_transport(
    monkeypatch, kind, failure
):
    import senior_robot.service_runtime as helper
    import vehicle_manager.simulation_runtime as simulation_cli
    from vehicle_manager import service

    import vehicle_core.owned_processes as owned

    with tempfile.TemporaryDirectory(prefix="isolation-") as directory:
        root = Path(directory).resolve()
        link, log_socket = FakeLink(1), LogSocket()
        agents, children = [], {}
        local_ready = asyncio.Event()
        agent_installed = asyncio.Event()
        spawn_calls = []
        processes = FixtureProcesses()

        def installed(agent):
            agents.append(agent)
            children["agent"].install_agent(agent)
            agent_installed.set()

        async def logs_run(self, url, token):
            await self.serve(log_socket)

        monkeypatch.setattr(Agent, "install_signal_handlers", installed)
        monkeypatch.setattr(composition, "WebSocketConnector", lambda *a: FakeConnector(link))
        monkeypatch.setattr(AgentLogConnection, "run", logs_run)
        credentials = Credentials(robot_id="robot-a", device_token="secret")
        monkeypatch.setattr(helper, "read_credentials", lambda path: credentials)
        monkeypatch.setattr(helper, "_motion_command", lambda *a: ["motion"])
        monkeypatch.setattr(helper, "_adapter_command", lambda *a: ["adapter"])
        monkeypatch.setattr(helper, "_ros_launch_command", lambda *a: ["camera"])
        monkeypatch.setattr(simulation_cli, "_notify", lambda message: None)

        async def group_stop(child):
            if child is not None:
                child.terminate()
                await child.wait()

        monkeypatch.setattr(helper, "_terminate_motion_stack", group_stop)

        async def ready(*args):
            if failure == "identity":
                raise ValueError("foreign adapter identity")
            local_ready.set()
            return None

        monkeypatch.setattr(helper, "_wait_for_adapter", ready)
        monkeypatch.setattr(simulation_cli, "_wait_for_adapter", ready)

        async def spawn(*args, env, **options):
            is_agent = args[0] == "agent" or "vehicle_manager.agent" in args
            name = (
                "agent"
                if is_agent
                else ("ros" if "simulation_motion.launch.py" in args else args[0])
            )
            spawn_calls.append(name)
            if name in {"motion", "ros"} and failure == "spawn":
                raise OSError("fixture ROS spawn failed")
            if is_agent:
                assert not children  # Report plane starts before every local child.
                monkeypatch.setenv(READ_FD, str(os.dup(int(env[READ_FD]))))
                monkeypatch.delenv("SENIOR_VERIFIED_ADAPTER_RUN", raising=False)
                config = composition.AgentConfig(
                    "robot-a",
                    "wss://cloud.test/ws/agent",
                    "secret",
                    root / "agent.db",
                    root / "agent.sock",
                )
                runner = asyncio.create_task(composition.run_agent(config))
                child = Child(name, runner)
            else:
                assert options["start_new_session"] is True
                child = Child(name)
            processes.add(child)
            children[name] = child
            return child

        monkeypatch.setattr(service, "spawn_registered", processes.registered_spawn)
        monkeypatch.setattr(service, "identity", processes.identity)
        monkeypatch.setattr(service, "OwnedProcesses", processes.owned)
        monkeypatch.setattr(
            service, "peer_identity", lambda: processes.identity(children["agent"].pid)
        )
        monkeypatch.setattr(owned, "identity", processes.identity)
        monkeypatch.setattr(owned, "group_active", processes.group_active)
        monkeypatch.setattr(helper.asyncio, "create_subprocess_exec", spawn)
        env = dict(os.environ)
        if kind == "real":
            profile = SimpleNamespace(ros_domain=17, ros_setup=None, navigation_parameters=None)
            runner = asyncio.create_task(helper.supervise(root, ["agent"], env, profile=profile))
        else:
            profile = SimpleNamespace(
                socket=root / "agent.sock",
                credentials=root / "device.json",
                video=False,
                ros_domain=73,
                cloud_url="wss://cloud.test/ws/agent",
                database=root / "agent.db",
                ros_setup=root / "setup.bash",
            )
            runner = asyncio.create_task(simulation_cli.supervise(profile, credentials))
        try:
            # Await actual installation rather than racing cold imports/DB setup
            # against the fault assertions' two-second observation window.
            readiness = asyncio.create_task(agent_installed.wait())
            try:
                await asyncio.wait({runner, readiness}, return_when=asyncio.FIRST_COMPLETED)
                if runner.done():
                    await runner
                    pytest.fail("supervisor ended before reporting")
            finally:
                readiness.cancel()
                await asyncio.gather(readiness, return_exceptions=True)
            await until(lambda: link.snapshots)
            agent = agents[0]
            if failure == "agent_exit":
                children["agent"].exit(78)
                assert await asyncio.wait_for(runner, 4) == 78
                assert all(c.stopped for n, c in children.items() if n != "agent")
                return
            if failure in {"exit", "adapter_exit"}:
                await local_ready.wait()
                name = (
                    "adapter"
                    if failure == "adapter_exit"
                    else ("motion" if kind == "real" else "ros")
                )
                failed_child = children[name]
                failed_child.exit(9)
                module, phase = name, "exited"
            else:
                module, phase = (
                    (
                        "adapter"
                        if kind == "real" and failure == "identity"
                        else "motion"
                        if kind == "real"
                        else "ros"
                    ),
                    "unavailable",
                )
            await until(
                lambda: module in agent.module_faults and agent.module_faults[module].phase == phase
            )
            await until(
                lambda: any(
                    s.vehicle_ui is not None
                    and module in s.vehicle_ui.module_faults
                    and s.vehicle_ui.module_faults[module].phase == phase
                    for s in link.snapshots
                )
            )
            beats = link.heartbeats
            await until(lambda: link.heartbeats > beats)
            assert agent.connection_epoch == 1 and not link.closed and not runner.done()
            if failure in {"exit", "adapter_exit"}:
                assert failed_child.stopped
            # Query through the real log wire/grant/service/store, not a logger mock.
            found = False
            for _ in range(100):
                await log_socket.requests.put(
                    json.dumps(
                        {"client": "a" * 32, "action": "query", "query": {"after": 0, "limit": 100}}
                    )
                )
                reply = await asyncio.wait_for(log_socket.replies.get(), 2)
                assert reply["ok"]
                found = any(
                    f"runtime module {module}: {phase}" in e["summary"]
                    for e in reply["data"]["entries"]
                )
                if found:
                    break
                await asyncio.sleep(0.01)
            assert found
            assert spawn_calls.count("agent") == 1
            if kind == "real":
                # At this observation point the fault may have crossed a 2s
                # backoff. Every motion attempt must match the same ledger;
                # reporting must not acquire another free initial attempt.
                durable = json.loads((root / "module-recovery.json").read_text())
                budget = next(
                    row for row in durable["modules"] if row["state"]["module_id"] == "motion_stack"
                )
                attempts = spawn_calls.count("motion")
                assert attempts == budget["state"]["retries_used"] + 1
                assert attempts == budget["state"]["owner_epoch"]
                assert 1 <= attempts <= 4
            else:
                assert spawn_calls.count("ros") == 1
            if kind == "real":
                client = IpcClient(root / "service.sock")
                try:
                    assert (await client.request("status"))["running"]
                    assert (await client.request("stop"))["ok"]
                finally:
                    await client.close()
            else:
                # Same callback as SIGTERM without sending a signal to pytest.
                asyncio.get_running_loop()._signal_handlers[15]._run()
            assert await asyncio.wait_for(runner, 4) == 0
            assert children["agent"].stopped
            assert not (root / "service.sock").exists()
        finally:
            # Stop initialized and still-bootstrapping Agent tasks before joining.
            # Registry retains prior children even when a retry replaces a name.
            for child in processes.children.values():
                child.terminate()
                if child.runner is not None and child.agent is None and not child.runner.done():
                    child.runner.cancel()
            if not runner.done():
                runner.cancel()
            await asyncio.gather(runner, return_exceptions=True)
            await asyncio.gather(
                *(c.runner for c in processes.children.values() if c.runner), return_exceptions=True
            )


@pytest.mark.parametrize("code", [0, 7])
def test_launch_exit_only_reports_lifecycle(monkeypatch, code):
    events = LifecycleEvents()
    try:
        monkeypatch.setenv("SENIOR_RUNTIME_EVENTS_WRITE_FD", str(events.writer))
        assert report_ros_exit(SimpleNamespace(pid=4321, returncode=code), None) == []
        raw = os.read(events.reader, 2048)
        assert json.loads(raw)["returncode"] == code
        for filename in ("safety_motion.launch.py", "simulation_motion.launch.py"):
            package = "senior_sim" if filename.startswith("simulation_") else "senior_robot"
            source = Path("ros2/src", package, "launch", filename).read_text()
            assert "OnProcessExit(on_exit=report_ros_exit)" in source
            # Cleanup OnShutdown handlers do not request a launch-wide shutdown.
            assert not any(
                isinstance(node, ast.Call)
                and (
                    (isinstance(node.func, ast.Name) and node.func.id == "Shutdown")
                    or (isinstance(node.func, ast.Attribute) and node.func.attr == "Shutdown")
                )
                for node in ast.walk(ast.parse(source))
            )
    finally:
        events.close()


@pytest.mark.parametrize("retired", [False, True])
async def test_task_failure_uses_actual_durable_pause_owner(tmp_path, retired):
    from test_task_ownership import start
    from vehicle_manager.storage.bindings import Database

    async with Database(tmp_path / "task.db") as database:
        runtime, executor, nav, live, identity = await start(database)
        nav.retired = retired
        assert await composition.pause_failed_tasks(executor) is retired
        state = await executor.lifecycle.store.load(identity)
        assert state.phase == ("paused" if retired else "revoking")
        assert state.stopped_for == "pause"
        assert [e.kind for e in nav.effects].count("plan") == 1
        assert any(e.kind == "revoke" for e in nav.effects)
        if not retired:
            assert await executor.lifecycle.store.active_effects(identity)


async def test_observer_eof_is_reported_by_actual_agent_without_exiting(monkeypatch, tmp_path):
    from agent_fakes import FakeHome, FakeMaps, FakeMotion, FakeState, FakeTasks
    from vehicle_manager.agent.production_bindings import AgentJournal
    from vehicle_manager.storage.bindings import Database

    from vehicle_core.lifecycle_events import observe

    events = LifecycleEvents()
    reader = os.dup(events.reader)
    link = FakeLink(1)
    async with Database(tmp_path / "robot.db") as database:
        journal = AgentJournal(database, robot_id="robot-a")
        await journal.prepare()

        async def observer():
            await observe(reader, agent.report_runtime_event)

        agent = Agent(
            "robot-a",
            connector=FakeConnector(link),
            journal=journal,
            tasks=FakeTasks(),
            home=FakeHome(),
            maps=FakeMaps(),
            state=FakeState(),
            motion=FakeMotion(),
            background={"observer": observer},
            heartbeat_ms=20,
        )
        runner = asyncio.create_task(agent.run())
        try:
            await until(lambda: agent.connected)
            events.close()
            await until(lambda: "observer" in agent.module_faults)
            beats = link.heartbeats
            await until(lambda: link.heartbeats > beats)
            assert not runner.done() and not link.closed
        finally:
            agent.request_shutdown()
            await asyncio.wait_for(runner, 2)
            events.close()


async def test_manual_transport_failure_retires_authority_without_cloud_disconnect(
    monkeypatch, tmp_path
):
    from agent_fakes import FakeHome, FakeMaps, FakeMotion, FakeState, FakeTasks, velocity
    from vehicle_manager.agent.production_bindings import AgentJournal
    from vehicle_manager.storage.bindings import Database

    from vehicle_core.ipc import IpcError

    class Motion(FakeMotion):
        sends = 0

        async def send_intent(self, *args, **kwargs):
            self.sends += 1
            raise IpcError("intent EOF")

    link, motion = FakeLink(1), Motion()
    async with Database(tmp_path / "robot.db") as database:
        journal = AgentJournal(database, robot_id="robot-1")
        await journal.prepare()
        agent = Agent(
            "robot-1",
            connector=FakeConnector(link),
            journal=journal,
            tasks=FakeTasks(),
            home=FakeHome(),
            maps=FakeMaps(),
            state=FakeState(),
            motion=motion,
            heartbeat_ms=20,
        )
        runner = asyncio.create_task(agent.run())
        try:
            await until(lambda: agent.connected)
            link.inbox.put_nowait(velocity())
            await until(lambda: "manual" in agent.module_faults)
            link.inbox.put_nowait(velocity(seq=20))
            beats = link.heartbeats
            await until(lambda: link.heartbeats > beats and link.inbox.empty())
            assert motion.sends == 1 and "forward:control.release" in motion.events
            assert not link.closed and not runner.done()
        finally:
            agent.request_shutdown()
            await asyncio.wait_for(runner, 2)


@pytest.mark.parametrize("module", ["tasks", "logs"])
async def test_failed_background_module_stops_without_stopping_report_plane(tmp_path, module):
    from agent_fakes import FakeHome, FakeMaps, FakeMotion, FakeState, FakeTasks
    from vehicle_manager.agent.production_bindings import AgentJournal
    from vehicle_manager.storage.bindings import Database

    calls = []
    trigger = asyncio.Event()

    async def background():
        calls.append(module)
        await trigger.wait()
        raise RuntimeError(f"{module} failed")

    link = FakeLink(1)
    async with Database(tmp_path / "robot.db") as database:
        journal = AgentJournal(database, robot_id="robot-a")
        await journal.prepare()
        agent = Agent(
            "robot-a",
            connector=FakeConnector(link),
            journal=journal,
            tasks=FakeTasks(),
            home=FakeHome(),
            maps=FakeMaps(),
            state=FakeState(),
            motion=FakeMotion(),
            background={module: background},
            heartbeat_ms=20,
        )
        runner = asyncio.create_task(agent.run())
        try:
            await until(lambda: agent.connected)
            trigger.set()
            await until(lambda: module in agent.module_faults)
            beats = link.heartbeats
            await until(lambda: link.heartbeats > beats)
            assert calls == [module] and not runner.done() and not link.closed
        finally:
            agent.request_shutdown()
            await asyncio.wait_for(runner, 2)


async def test_retired_straggler_cannot_issue_new_motion_or_reply(tmp_path):
    from agent_fakes import FakeHome, FakeMaps, FakeMotion, FakeState, FakeTasks, simple
    from vehicle_manager.agent.dispatcher import Deadlines
    from vehicle_manager.agent.production_bindings import AgentJournal
    from vehicle_manager.storage.bindings import Database

    from vehicle_core.errors import DomainError
    from vehicle_core.values import OperationResult, OperationStatus

    first, second = FakeLink(1), FakeLink(2)
    connector, motion = FakeConnector(first), FakeMotion()
    entered, release = asyncio.Event(), asyncio.Event()
    errors = []
    async with Database(tmp_path / "robot.db") as database:
        journal = AgentJournal(database, robot_id="robot-1")
        await journal.prepare()
        agent = Agent(
            "robot-1",
            connector=connector,
            journal=journal,
            tasks=FakeTasks(),
            home=FakeHome(),
            maps=FakeMaps(),
            state=FakeState(),
            motion=motion,
            deadlines=Deadlines(safety_ms=30.0),
            heartbeat_ms=20,
            retry_delay_ms=1,
        )
        runner = asyncio.create_task(agent.run())

        async def stubborn():
            entered.set()
            while not release.is_set():
                try:
                    await release.wait()
                except asyncio.CancelledError:
                    pass
            try:
                await agent.dispatch(simple("control.acquire", seq=1))
            except DomainError as exc:
                errors.append(exc)
            await agent._reply(
                first,
                simple("drive.stop", seq=2),
                result=OperationResult("old", OperationStatus.SUCCEEDED),
            )

        worker = None
        try:
            await until(lambda: agent.connected)
            worker = agent._spawn(stubborn())
            await entered.wait()
            first.drop()
            connector.add(second)
            await until(lambda: agent.connection_epoch == 2)
            assert worker in agent._stragglers and worker in agent._inflight
            release.set()
            await worker
            assert errors and "forward:control.acquire" not in motion.events
            assert not first.responses and not second.responses
            assert not runner.done() and not second.closed
        finally:
            release.set()
            agent.request_shutdown()
            await asyncio.wait_for(runner, 2)
            if worker:
                await worker


@pytest.mark.parametrize("capacity", [False, True])
async def test_safety_delivery_fault_preserves_cloud_and_never_claims_success(tmp_path, capacity):
    from agent_fakes import FakeHome, FakeMaps, FakeMotion, FakeState, FakeTasks, simple
    from vehicle_manager.agent.main import MAX_SAFETY_PENDING
    from vehicle_manager.agent.production_bindings import AgentJournal
    from vehicle_manager.storage.bindings import Database

    from vehicle_core.ipc import IpcError

    entered, release = asyncio.Event(), asyncio.Event()

    class Motion(FakeMotion):
        deliveries = 0

        async def estop_received(self, envelope, *, received_steady):
            self.deliveries += 1
            entered.set()
            if capacity:
                await release.wait()
            raise IpcError("estop outcome unconfirmed")

    link, motion = FakeLink(1), Motion()
    async with Database(tmp_path / "robot.db") as database:
        from test_task_ownership import start

        _, executor, nav, _, identity = await start(database)

        async def pause_owner(name):
            assert name == "motion_delivery"
            await composition.pause_failed_tasks(executor)

        journal = AgentJournal(database, robot_id="robot-1")
        await journal.prepare()
        agent = Agent(
            "robot-1",
            connector=FakeConnector(link),
            journal=journal,
            tasks=FakeTasks(),
            home=FakeHome(),
            maps=FakeMaps(),
            state=FakeState(),
            motion=motion,
            background_fault=pause_owner,
            heartbeat_ms=20,
        )
        runner = asyncio.create_task(agent.run())
        try:
            await until(lambda: agent.connected)
            link.inbox.put_nowait(simple("safety.estop", seq=1))
            if capacity:
                await entered.wait()
                for seq in range(2, MAX_SAFETY_PENDING + 3):
                    link.inbox.put_nowait(simple("safety.estop", seq=seq))
                await until(lambda: len(agent._safety_pending) == MAX_SAFETY_PENDING)
                await until(lambda: any(r.payload.error for r in link.responses))
                assert len(agent._safety_pending) <= MAX_SAFETY_PENDING
                release.set()
            await until(lambda: "motion_delivery" in agent.module_faults)
            beats = link.heartbeats
            await until(lambda: link.heartbeats > beats)
            assert not agent.auth_rejected and not agent.runtime_failed
            assert not runner.done() and not link.closed
            assert not any(r.payload.ok for r in link.responses)
            await until(lambda: agent._safety_fault_task and agent._safety_fault_task.done())
            assert (await executor.lifecycle.store.load(identity)).phase == "revoking"
            assert [e.kind for e in nav.effects].count("plan") == 1
        finally:
            release.set()
            agent.request_shutdown()
            await asyncio.wait_for(runner, 2)


async def test_reporting_ready_cannot_revive_failed_local_module(tmp_path):
    from agent_fakes import FakeHome, FakeMaps, FakeMotion, FakeState, FakeTasks
    from vehicle_manager.agent.production_bindings import AgentJournal
    from vehicle_manager.storage.bindings import Database

    async with Database(tmp_path / "robot.db") as database:
        journal = AgentJournal(database, robot_id="robot-a")
        await journal.prepare()
        agent = Agent(
            "robot-a",
            connector=FakeConnector(),
            journal=journal,
            tasks=FakeTasks(),
            home=FakeHome(),
            maps=FakeMaps(),
            state=FakeState(),
            motion=FakeMotion(),
        )
        await agent._background_fault("logs", "log driver stopped")
        agent.report_runtime_event(ModuleFault(module="logs", phase="ready", detail="reported"))
        assert "logs" in agent.failed_modules
        assert agent.module_faults["logs"].phase == "failed"


@pytest.mark.parametrize("lost_reply", [None, "submit", "async"])
async def test_service_private_provider_rejects_foreign_run_and_epoch(
    monkeypatch, tmp_path, lost_reply
):
    import sys
    from dataclasses import replace

    import senior_robot.service_runtime as helper
    from vehicle_manager import service

    from vehicle_core.owned_processes import ProcessIdentity
    from vehicle_core.recovery_transport import ProviderRequest

    captured, children = {}, []

    class Server:
        def __init__(self, path, handler, **kwargs):
            captured["handle"] = handler

        async def start(self):
            pass

        async def close(self):
            pass

    class Learning:
        async def start(self):
            pass

        async def close(self):
            pass

    async def prepare(path):
        pass

    original = asyncio.create_subprocess_exec

    async def spawn(*args, **kwargs):
        child = await original(*args, **kwargs)
        children.append(child)
        return child

    monkeypatch.setattr(asyncio, "create_subprocess_exec", spawn)
    ports = replace(
        helper._ports(),
        server=Server,
        learning=lambda path: Learning(),
        start_environment=lambda env, root: {
            **env,
            "SENIOR_STARTUP_LEARNING_CLAIM": str(root / "claim"),
        },
        prepare_socket=prepare,
        record=lambda *args: None,
    )
    runner = asyncio.create_task(
        service.supervise(
            tmp_path,
            [sys.executable, "-c", "import time;time.sleep(60)"],
            dict(os.environ),
            ports=ports,
        )
    )
    try:
        await until(lambda: children and "handle" in captured)
        child = children[0]
        from vehicle_core.owned_processes import identity

        agent_peer = (
            identity(child.pid)
            if sys.platform == "linux"
            else ProcessIdentity(child.pid, 123, os.getpid(), os.getuid())
        )
        peer = agent_peer
        # The client socket runs in pytest; this captured-handler fixture supplies
        # the Agent helper proof at the OS boundary, not a SO_PEERCRED E2E claim.
        monkeypatch.setattr(service, "peer_identity", lambda: peer)
        handle = captured["handle"]
        snapshot = (await handle({"v": 1, "type": "module.status"}))["data"]
        if lost_reply is not None:
            from vehicle_core.ipc import IpcError, IpcServer
            from vehicle_core.recovery_transport import RecoveryProviderClient

            grants, attempts = [], []

            class DropFirstGrant(IpcServer):
                async def _answer(self, request):
                    if request.get("action") == "attempt":
                        attempts.append(request)
                    reply = await super()._answer(request)
                    if request.get("action") == "attempt" and reply.get("permit", {}).get(
                        "allowed"
                    ):
                        grants.append(reply["permit"])
                        if len(grants) == 1:
                            if lost_reply == "async":
                                # Exercise the regular timeout path too: the grant
                                # is durable while this response exceeds the 1s RPC limit.
                                await asyncio.sleep(1.1)
                            raise IpcError("grant committed; reply deliberately lost")
                    return reply

            with tempfile.TemporaryDirectory(prefix="permit-", dir="/tmp") as directory:
                path = Path(directory).resolve() / "loss.sock"
                listener = DropFirstGrant(path, handle)
                await listener.start()
                provider = RecoveryProviderClient(
                    "mapping_runtime", path=path, run_id=snapshot["service_run_id"]
                )

                async def exchange(action, **kwargs):
                    if lost_reply == "submit":
                        future = provider.submit(action, **kwargs)
                        assert future is not None
                        return await asyncio.wrap_future(future)
                    return await provider.request(action, **kwargs)

                async def module_state():
                    data = (await handle({"v": 1, "type": "module.status"}))["data"]
                    row = next(
                        row for row in data["modules"] if row["module_id"] == "mapping_runtime"
                    )
                    return data["service_run_id"], row

                def assert_live_owner():
                    assert child.returncode is None
                    os.kill(child.pid, 0)
                    if sys.platform == "linux":
                        proof = identity(child.pid)
                        assert proof.pid == agent_peer.pid == child.pid
                        assert proof.birth == agent_peer.birth
                        assert proof.uid == agent_peer.uid == os.getuid()
                        assert not proof.zombie

                # Linux can prove the prior owner still lives, so this earlier
                # guard rejects identity replacement before settlement's actor check.
                rejection = (
                    "^old provider remains alive$"
                    if sys.platform == "linux"
                    else "^foreign attempt settlement$"
                )
                try:
                    missed = await exchange("attempt")
                    assert not missed.ok
                    current = (await handle({"v": 1, "type": "module.status"}))["data"]
                    state = next(
                        row for row in current["modules"] if row["module_id"] == "mapping_runtime"
                    )
                    assert state["phase"] == "backoff", "lost grant stranded owner in starting"
                    replay = attempts[0]
                    assert not (await handle(replay))["permit"]["allowed"]
                    settlement = {**replay, "action": "settle"}
                    before_claim = await module_state()
                    assert_live_owner()
                    with pytest.raises(ValueError, match=rejection):
                        await handle({**settlement, "claim": "f" * 32})
                    assert await module_state() == before_claim
                    with pytest.raises(ValueError, match="stale provider run"):
                        await handle({**settlement, "service_run_id": "old"})
                    before_birth = await module_state()
                    assert_live_owner()
                    peer = replace(agent_peer, birth=agent_peer.birth + 1)
                    try:
                        with pytest.raises(ValueError, match=rejection):
                            await handle(settlement)
                    finally:
                        peer = agent_peer  # Management reads require the correct proof.
                    assert await module_state() == before_birth
                    assert (await handle(settlement))["ok"]
                    assert (await handle(settlement))["permit"]["state_revision"] == state[
                        "state_revision"
                    ]
                    for retry in range(1, 4):
                        await asyncio.sleep(2.02)
                        reply = await exchange("attempt")
                        assert reply.ok and reply.permit.allowed
                        assert reply.permit.owner_epoch == retry + 1
                        assert (
                            await exchange("failed", reason="fixture exit", cleanup_proven=True)
                        ).ok
                    await asyncio.sleep(2.02)
                    assert not (await exchange("attempt")).permit.allowed
                    assert len(grants) == 4
                    current = (await handle({"v": 1, "type": "module.status"}))["data"]
                    state = next(
                        row for row in current["modules"] if row["module_id"] == "mapping_runtime"
                    )
                    assert state["phase"] == "exhausted" and state["retries_used"] == 3
                finally:
                    provider.close()
                    await listener.close()
            await handle({"v": 1, "type": "stop"})
            assert await asyncio.wait_for(runner, 4) == 0
            return
        body = ProviderRequest(
            v=1,
            action="attempt",
            module_id="mapping_runtime",
            claim="c" * 32,
            attempt_sequence=1,
            service_run_id=snapshot["service_run_id"],
        )
        with pytest.raises(ValueError, match="stale provider run"):
            await handle({**body.model_dump(), "service_run_id": "old"})
        permission = await handle(body.model_dump())
        assert permission["permit"]["allowed"]
        with pytest.raises(ValueError, match="stale provider epoch"):
            await handle({**body.model_dump(), "action": "health", "owner_epoch": 99})
        current = {
            **body.model_dump(),
            "attempt_sequence": 0,
            "owner_epoch": permission["permit"]["owner_epoch"],
        }

        async def provider(action, **fields):
            return await handle({**current, "action": action, **fields})

        async def token():
            until = asyncio.get_running_loop().time() + 3
            while asyncio.get_running_loop().time() < until:
                reply = await provider("probe.wait")
                assert not reply["probe_failed"]
                if reply["probe_token"]:
                    return reply["probe_token"]
            pytest.fail("mapping silence did not deliver a probe token")

        assert (await provider("health", sequence=1, reported_at=time.monotonic()))["ok"]
        first = await token()
        assert (
            await provider("health", sequence=1, reported_at=time.monotonic(), probe_token=first)
        )["ok"]
        assert (await provider("probe.wait"))["probe_token"] == first, "duplicate answered probe"
        assert (await provider("health", sequence=2, reported_at=time.monotonic()))["ok"]
        assert (await provider("probe.wait"))["probe_token"] == 0, "real progress did not end probe"
        second = await token()
        assert second != first
        assert (
            await provider("health", sequence=3, reported_at=time.monotonic(), probe_token=second)
        )["ok"]
        assert (await provider("probe.wait"))["probe_token"] == 0
        await token()
        assert (await provider("retire"))["ok"]
        with pytest.raises(ValueError, match="stale probe listener"):
            await provider("probe.wait")
        assert child.returncode is None
        peer = ProcessIdentity(os.getpid(), 123, 1, os.getuid())
        with pytest.raises(ValueError, match="foreign"):
            await handle(body.model_dump())
        await handle({"v": 1, "type": "stop"})
        assert await asyncio.wait_for(runner, 4) == 0
    finally:
        if not runner.done():
            runner.cancel()
        await asyncio.gather(runner, return_exceptions=True)


@pytest.mark.parametrize(
    "offered_run,managed,accepted",
    [
        (None, True, False),
        ("a" * 32, True, False),
        ("b" * 32, True, True),
        (None, False, True),
    ],
)
async def test_video_offer_is_bound_to_service_run_before_session_factory(
    tmp_path, offered_run, managed, accepted
):
    from agent_fakes import FakeHome, FakeMaps, FakeMotion, FakeState, FakeTasks
    from senior_contracts.wire import ModuleRecoverySnapshot, SdpPayload, VideoSdpEnvelope
    from vehicle_manager.agent.production_bindings import AgentJournal
    from vehicle_manager.media.stream import SessionDescription
    from vehicle_manager.storage.bindings import Database

    class Link(FakeLink):
        def __init__(self):
            super().__init__(1)
            self.video = asyncio.Queue()

        async def send_video(self, frame):
            await self.video.put(frame)

    class Recovery:
        async def status(self):
            return ModuleRecoverySnapshot(service_run_id="b" * 32, modules=[])

        async def restart(self, body):
            raise AssertionError("not a recovery request")

        async def result(self, restart_id):
            raise AssertionError("not a recovery request")

    made = []

    class Session:
        async def offer(self, robot_id, description):
            return SessionDescription("answer", "answer-sdp")

        async def add_ice_candidate(self, candidate):
            pass

        async def close(self):
            pass

    def factory():
        made.append(True)
        return Session()

    link = Link()
    async with Database(tmp_path / "agent.db") as database:
        journal = AgentJournal(database, robot_id="robot-1")
        await journal.prepare()
        agent = Agent(
            "robot-1",
            connector=FakeConnector(link),
            journal=journal,
            tasks=FakeTasks(),
            home=FakeHome(),
            maps=FakeMaps(),
            state=FakeState(),
            motion=FakeMotion(),
            video_session=factory,
            heartbeat_ms=20,
        )
        if managed:
            agent.attach_module_recovery(Recovery())
        running = asyncio.create_task(agent.run())
        try:
            await until(lambda: link.snapshots and agent.connected)
            await link.inbox.put(
                VideoSdpEnvelope(
                    v=1,
                    type="video.offer",
                    robot_id="robot-1",
                    session_id="viewer",
                    request_id="offer",
                    seq=1,
                    connection_epoch=1,
                    expires_at=time.time() + 5,
                    payload=SdpPayload(sdp="offer-sdp", service_run_id=offered_run),
                )
            )
            reply = await asyncio.wait_for(link.video.get(), 1)
            assert reply.type == ("video.answer" if accepted else "video.close")
            assert bool(made) is accepted
        finally:
            agent.request_shutdown()
            await asyncio.wait_for(running, 2)
