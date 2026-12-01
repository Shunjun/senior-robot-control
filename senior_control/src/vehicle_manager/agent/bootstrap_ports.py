"""Explicit production assembly inputs, without importing legacy or ROS implementations."""

from __future__ import annotations

from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Protocol

from senior_contracts.json_types import JsonObject

from vehicle_core.errors import DomainError
from vehicle_manager.agent.local_adapters import (
    IpcHomePort,
    IpcMapPort,
    IpcNavigation,
    IpcState,
    TaskAwareMotion,
)
from vehicle_manager.agent.local_clients import LocalClient, MapReader
from vehicle_manager.agent.mapping_catalog import MappingRequests, ProductionMappingRequests
from vehicle_manager.agent.production_bindings import (
    AgentJournal,
    AgentLogConnection,
    SettingsRuntime,
    VehicleLogService,
    WebSocketConnector,
)
from vehicle_manager.agent.request_bindings import LifecycleNavigationOperations, StoreTaskPort
from vehicle_manager.agent.runtime_bindings import Agent
from vehicle_manager.agent.snapshot_bindings import SnapshotState
from vehicle_manager.agent.workspace import WorkspaceReader
from vehicle_manager.media.stream import VideoSession
from vehicle_manager.storage.bindings import Database
from vehicle_manager.storage.domain_bindings import TaskStore, WaypointStore
from vehicle_manager.tasks.execution_bindings import TaskExecutor
from vehicle_manager.tasks.lifecycle_store import Admission
from vehicle_manager.tasks.navigation_port import TaskNavigation
from vehicle_manager.tasks.runtime import TaskRuntime

if TYPE_CHECKING:
    from senior_mapping.workspace import WorkspaceGrid


class AgentConfiguration(Protocol):
    @property
    def robot_id(self) -> str: ...
    @property
    def cloud_url(self) -> str: ...
    @property
    def device_token(self) -> str: ...
    @property
    def database_path(self) -> Path: ...
    @property
    def socket_path(self) -> Path: ...
    @property
    def workspace_map_bundle(self) -> Path | None: ...
    @property
    def workspace_map_sha256(self) -> str | None: ...


class IpcFactory(Protocol):
    def __call__(
        self,
        path: Path,
        *,
        timeout_ms: float = 1000.0,
        robot_id: str | None = None,
        ros_domain: int | None = None,
        owner_record: str | None = None,
    ) -> LocalClient: ...


class WorkspaceFactory(Protocol):
    def __call__(
        self,
        robot_id: str,
        tasks: TaskStore,
        waypoints: WaypointStore,
        maps: MapReader,
        *,
        exported_grid: WorkspaceGrid | None = None,
    ) -> WorkspaceReader: ...


class TaskRuntimeFactory(Protocol):
    def __call__(
        self,
        database: Database,
        tasks: TaskStore,
        navigation: TaskNavigation,
        *,
        boot_id: str,
        connected: Callable[[], bool] | None = None,
        admission: Admission | None = None,
    ) -> tuple[TaskRuntime, TaskExecutor]: ...


class MappingFactory(Protocol):
    def __call__(
        self,
        database: Database,
        reads: LocalClient,
        writes: LocalClient,
        *,
        robot_id: str,
        root: Path | None = None,
        waypoints: WaypointStore | None = None,
        checkpoint_delay_s: float = 10.0,
    ) -> Awaitable[MappingRequests | ProductionMappingRequests | None]: ...


@dataclass(frozen=True)
class MediaBinding:
    session: Callable[[], VideoSession | None]
    close: Callable[[], Awaitable[None]]


@dataclass(frozen=True)
class AgentBootstrapPorts:
    configure_diagnostics: Callable[[], object]
    database: type[Database]
    tasks: type[TaskStore]
    waypoints: type[WaypointStore]
    journal: type[AgentJournal]
    ipc: IpcFactory
    motion: type[TaskAwareMotion]
    state: type[IpcState]
    workspace: WorkspaceFactory
    home: type[IpcHomePort]
    maps: type[IpcMapPort]
    navigation: type[IpcNavigation]
    build_task_runtime: TaskRuntimeFactory
    settings_runtime: type[SettingsRuntime]
    log_service: type[VehicleLogService]
    log_connection: type[AgentLogConnection]
    navigation_actions: type[LifecycleNavigationOperations]
    snapshot_state: type[SnapshotState]
    connector: type[WebSocketConnector]
    store_task_port: type[StoreTaskPort]
    agent: type[Agent]
    load_exported_grid: Callable[[Path, str, str], WorkspaceGrid]
    media: Callable[[], MediaBinding]
    observe: Callable[[int, Callable[[JsonObject], None]], Awaitable[None]]
    read_fd: str
    error: type[DomainError]
    mapping_requests: MappingFactory | None = None
