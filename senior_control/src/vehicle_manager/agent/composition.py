"""Original management bootstrap orchestration over explicit production effects."""

import asyncio
import logging
import os
import time
import uuid
from collections.abc import AsyncIterator, Callable
from contextlib import asynccontextmanager
from dataclasses import replace
from datetime import datetime, timezone
from typing import Literal, Protocol, TypeVar

from senior_contracts.json_types import JsonObject
from senior_contracts.snapshot import ModuleFault

from vehicle_core.values import OperationResult
from vehicle_manager.agent.bootstrap_ports import (
    AgentBootstrapPorts,
    AgentConfiguration,
)
from vehicle_manager.agent.dispatcher import Deadlines, HomePort
from vehicle_manager.agent.local_clients import LocalClient, MapReader, MapWriter
from vehicle_manager.agent.logs_wire import (
    AgentLogHandler,
    CloudLogGrants,
    ServiceModuleRecovery,
    monitor_camera_recovery,
)
from vehicle_manager.agent.main import Agent
from vehicle_manager.agent.mapping_catalog import ProductionMappingRequests
from vehicle_manager.agent.settings_wire import SettingsRuntime
from vehicle_manager.observability import APPLICATION_LOG_NAMES
from vehicle_manager.performance.monitor import PerformanceMonitor
from vehicle_manager.settings.models import vehicle_settings_profile
from vehicle_manager.settings.service import RuntimeGate, SettingsService
from vehicle_manager.settings.store import SettingsStore
from vehicle_manager.storage.bindings import Database
from vehicle_manager.tasks.executor import NavigationPort, TaskExecutor
from vehicle_manager.tasks.lifecycle import Context
from vehicle_manager.tasks.lifecycle_service import LifecycleService
from vehicle_manager.tasks.lifecycle_store import Admission, ContextProvider, LifecycleStore
from vehicle_manager.tasks.models import ExecutionContext
from vehicle_manager.tasks.navigation_port import NavigationEffects, TaskNavigation
from vehicle_manager.tasks.runtime import TaskRuntime
from vehicle_manager.tasks.store import TaskStore
from vehicle_manager.vehicle_logs.store import VehicleLogStore

logger = logging.getLogger("vehicle_manager.agent")
ExecutorT = TypeVar("ExecutorT", bound=TaskExecutor)


ExecutorCo = TypeVar("ExecutorCo", bound=TaskExecutor, covariant=True)


class ExecutorFactory(Protocol[ExecutorCo]):
    def __call__(
        self,
        database: Database,
        store: TaskStore,
        navigation: NavigationPort | None,
        *,
        lifecycle: LifecycleService | None = None,
    ) -> ExecutorCo: ...


class EffectsFactory(Protocol):
    def __call__(
        self, store: LifecycleStore, navigation: TaskNavigation, *, timeout_ms: float = 300.0
    ) -> NavigationEffects: ...


def build_task_runtime(
    database: Database,
    tasks: TaskStore,
    navigation: TaskNavigation,
    *,
    boot_id: str,
    connected: Callable[[], bool] | None = None,
    admission: Admission | None = None,
    executor_factory: ExecutorFactory[ExecutorT],
    navigation_effects: EffectsFactory,
) -> tuple[TaskRuntime, ExecutorT]:
    """Assembly only; all transitions and effects stay in the task driver/ports."""
    durable = LifecycleStore(tasks, boot_id=boot_id, admission=admission)
    effects = navigation_effects(durable, navigation)

    def current() -> Context:
        value = executor.current_context()
        return replace(value, connected=connected()) if connected is not None else value

    service = LifecycleService(durable, effects, context=current)
    executor = executor_factory(database, tasks, None, lifecycle=service)
    return TaskRuntime(tasks, executor), executor


async def pause_failed_tasks(executor: TaskExecutor) -> bool:
    """Use the existing durable owner; absence of a revoke proof remains pending."""
    retired = await executor.control_current("pause", "runtime-tasks-failed")
    if retired is None:
        return True
    assert executor.lifecycle is not None
    current = await executor.lifecycle.store.load(retired[0])
    return current.phase in {"paused", "succeeded", "failed", "canceled"}


async def run_agent(config: AgentConfiguration, *, ports: AgentBootstrapPorts) -> int:
    ports.configure_diagnostics()
    async with ports.database(config.database_path) as database:
        tasks = ports.tasks(database, robot_id=config.robot_id)
        waypoints = ports.waypoints(database, robot_id=config.robot_id)
        journal = ports.journal(database, robot_id=config.robot_id)
        await tasks.prepare()
        await waypoints.prepare()
        try:
            await journal.prepare()
        except Exception:
            logger.exception("could not initialize agent operation journal")
            return 78
        domain_value = os.environ.get("SENIOR_EXPECTED_ROS_DOMAIN")
        domain = int(domain_value) if domain_value is not None else None

        def ipc(*, timeout_ms: float = 1000.0) -> LocalClient:
            return ports.ipc(
                config.socket_path,
                timeout_ms=timeout_ms,
                robot_id=config.robot_id,
                ros_domain=domain,
                owner_record=os.environ.get("SENIOR_VERIFIED_ADAPTER_RUN"),
            )

        motion = ports.motion(
            ipc(),
            intent_client=ipc(),
            disable_client=ipc(),
            safety_client=ipc(),
        )
        state_client = ipc()
        map_client = ipc(timeout_ms=30000.0)
        navigation_client = ipc(timeout_ms=3000.0)
        workspace_client = ipc()
        display_client = ipc()
        mapping_protocol_version: Literal[1, 2] | None = None
        map_requests: MapWriter = map_client
        workspace_requests: MapReader = workspace_client
        mapped = None
        if ports.mapping_requests is not None:
            mapped = await ports.mapping_requests(
                database,
                workspace_client,
                map_client,
                robot_id=config.robot_id,
                root=config.database_path.parent / "active-mapping",
                waypoints=waypoints,
            )
            if mapped is not None:
                map_requests = workspace_requests = mapped
                mapping_protocol_version = 2 if isinstance(mapped, ProductionMappingRequests) else 1
        state = ports.state(
            mapped.state_requests(state_client)
            if isinstance(mapped, ProductionMappingRequests)
            else state_client
        )
        exported_grid = None
        if config.workspace_map_bundle is not None and config.workspace_map_sha256 is not None:
            try:
                exported_grid = await asyncio.to_thread(
                    ports.load_exported_grid,
                    config.workspace_map_bundle,
                    config.workspace_map_sha256,
                    config.robot_id,
                )
            except (ports.error, OSError):
                logger.warning("configured workspace display map is unavailable", exc_info=True)
        workspace = ports.workspace(
            config.robot_id, tasks, waypoints, workspace_requests, exported_grid=exported_grid
        )
        display = ports.workspace(
            config.robot_id,
            tasks,
            waypoints,
            mapped if mapped is not None else display_client,
            exported_grid=exported_grid,
        )
        home: HomePort = ports.home(
            mapped.state_requests(state_client)
            if isinstance(mapped, ProductionMappingRequests)
            else state_client,
            waypoints,
            robot_id=config.robot_id,
        )
        if isinstance(mapped, ProductionMappingRequests):
            home = mapped.coordinate_home(home)
        agent: Agent[OperationResult]
        navigation = ports.navigation(
            navigation_client,
            waypoints,
            tasks=tasks,
        )
        context = ExecutionContext(False, False, False, False, None)

        settings_runtime: SettingsRuntime
        gate = RuntimeGate(
            lambda: settings_runtime.check(), refresh=lambda: settings_runtime.refresh()
        )

        @asynccontextmanager
        async def task_commit() -> AsyncIterator[ContextProvider]:
            while True:
                generation = gate.generation
                # Sample outside the gate; failed reads never reuse an earlier context.
                try:
                    sampled = await state.read()
                except ports.error:
                    # Withdrawal/recovery still commits; no new motion may use an old sample.
                    local = ExecutionContext(False, False, False, False, None)
                else:
                    local = sampled.for_tasks(agent.connected)
                    if "tasks" in agent.failed_modules:
                        local = replace(local, admission_ready=False)
                    authority = sampled.manual_authority
                    local = replace(
                        local,
                        manual_driving=local.manual_driving
                        or bool(authority and authority.state in {"prepared", "active"}),
                    )
                async with gate.lock:
                    if gate.generation != generation:
                        continue
                    gate.invalidate()
                    admitted_generation = gate.generation

                    # This provider rechecks the original sample's expiry inside
                    # the SQLite transaction, even if it waited for a DB writer.
                    def current(
                        local: ExecutionContext = local, generation: int = admitted_generation
                    ) -> Context:
                        if gate.generation != generation:
                            return Context(agent.connected, False)
                        return replace(executor.current_context(local), connected=agent.connected)

                    yield current
                    return

        runtime, executor = ports.build_task_runtime(
            database,
            tasks,
            navigation,
            boot_id=uuid.uuid4().hex,
            connected=lambda: agent.connected,
            admission=task_commit,
        )
        motion.bind_tasks(executor)
        settings = None
        log_store = None
        logs = None
        log_connection = None
        log_handler = None
        previous_log_level = logger.level
        assert executor.lifecycle is not None
        settings_runtime = ports.settings_runtime(state, executor.lifecycle.store)
        settings = SettingsService(SettingsStore(database), vehicle_settings_profile(), gate)
        await settings.prepare()
        settings.start_debug_restore()
        candidate = VehicleLogStore(config.database_path.parent / "logs")
        try:
            await candidate.__aenter__()
        except (OSError, ValueError):
            logger.warning("vehicle log storage unavailable; control remains independent")
        else:
            log_store = candidate
            grants = CloudLogGrants()
            logs = ports.log_service(
                log_store, config.robot_id, grants, lambda: settings.published_snapshot
            )
            await logs.start()
            log_connection = ports.log_connection(logs, grants)
            log_handler = AgentLogHandler(logs)
            for name in APPLICATION_LOG_NAMES:
                logging.getLogger(name).addHandler(log_handler)
            logger.setLevel(logging.DEBUG)
            logger.info("agent_log_source_started", extra={"event": "agent_log_source_started"})
        motion.settings = settings
        navigation_actions = ports.navigation_actions(executor, state, workspace, waypoints)

        async def task_loop() -> None:
            nonlocal context
            while True:
                try:
                    live = await state.read()
                except ports.error:
                    context = ExecutionContext(False, False, False, False, None)
                else:
                    context = live.for_tasks(agent.connected)
                await runtime.tick(datetime.now(timezone.utc), time.monotonic(), context)
                await asyncio.sleep(0.2)

        media = ports.media()
        video_session = media.session

        async def cleanup() -> None:
            if isinstance(mapped, ProductionMappingRequests):
                try:
                    await mapped.close()
                except Exception:
                    logger.exception("Mapping shutdown did not save its final cut")
            await asyncio.gather(
                state_client.close(),
                map_client.close(),
                navigation_client.close(),
                workspace_client.close(),
                display_client.close(),
            )
            if log_handler is not None:
                for name in APPLICATION_LOG_NAMES:
                    logging.getLogger(name).removeHandler(log_handler)
                logger.setLevel(previous_log_level)
            try:
                if logs is not None:
                    await logs.close()
            finally:
                try:
                    if log_store is not None:
                        await log_store.__aexit__(None, None, None)
                finally:
                    if settings is not None:
                        await settings.close()
                    await media.close()

        async def background_fault(name: str) -> None:
            # Stop the failed task driver, persist pause/revoke through its sole owner.
            gate.invalidate()
            executor.context = replace(context, admission_ready=False)
            if not await pause_failed_tasks(executor):
                agent.report_runtime_event(
                    ModuleFault(
                        module="tasks",
                        phase="unconfirmed",
                        detail="task pause/revocation is pending",
                    )
                )

        performance = PerformanceMonitor()
        event_fd = os.environ.get(ports.read_fd)

        async def lifecycle_loop() -> None:
            assert event_fd is not None

            def receive(event: JsonObject) -> None:
                if event.get("module") == "resources":
                    performance.event(event)
                else:
                    agent.report_runtime_event(ModuleFault.model_validate(event))

            await ports.observe(int(event_fd), receive)
            # EOF is already recorded by observe; no global shutdown or restart.

        async def logs_loop() -> None:
            if log_connection is not None:
                await log_connection.run(config.cloud_url, config.device_token)

        recovery_port = (
            ServiceModuleRecovery(config.socket_path.with_name("service.sock"))
            if os.environ.get("SENIOR_RECOVERY_RUN")
            else None
        )

        async def camera_recovery_loop() -> None:
            if recovery_port is not None:
                await monitor_camera_recovery(recovery_port)

        agent = ports.agent(
            config.robot_id,
            connector=ports.connector(
                config.cloud_url,
                config.device_token,
                config.robot_id,
            ),
            journal=journal,
            tasks=ports.store_task_port(
                tasks, robot_id=config.robot_id, verify_workspace=workspace.verify_task_edit
            ),
            home=home,
            maps=ports.maps(map_requests),
            state=ports.snapshot_state(
                state,
                tasks,
                waypoints,
                display,
                navigation=navigation_actions,
                connected=lambda: agent.connected,
                epoch=lambda: agent.connection_epoch,
                manual_enabled=settings is not None,
                settings_enabled=settings is not None,
                logs_enabled=lambda: log_connection is not None and log_connection.connected,
            ),
            settings=settings,
            runtime_gate=gate,
            workspace=workspace,
            navigation=navigation_actions,
            motion=motion,
            video_session=video_session,
            performance=performance.read,
            mapping_protocol_version=mapping_protocol_version,
            map_root=config.database_path.parent / "map-transfer",
            background={
                "tasks": task_loop,
                "performance": performance.run,
                **({"camera_recovery": camera_recovery_loop} if recovery_port is not None else {}),
                **(
                    {"mapping": mapped.run} if isinstance(mapped, ProductionMappingRequests) else {}
                ),
                **({"logs": logs_loop} if logs is not None else {}),
                **({"observer": lifecycle_loop} if event_fd is not None else {}),
            },
            background_fault=background_fault,
            cleanup=cleanup,
            cleanup_timeout_ms=(
                Deadlines().map * 1000 if isinstance(mapped, ProductionMappingRequests) else None
            ),
            # Accepted tasks are vehicle-owned; only manual authority follows eligibility.
        )
        agent.attach_module_recovery(recovery_port)
        agent.install_signal_handlers()
        await agent.run()
        if agent.auth_rejected or agent.runtime_failed:
            return 78
        return 1 if agent.runtime_failed else 0
