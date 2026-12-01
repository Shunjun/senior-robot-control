"""Export real portable producer output, without a server or a vehicle.

Domain inputs and in-memory transports are fixtures. Snapshot serialization,
cloud caching/projection, exported-map WorkspaceReader, Agent log collection,
log relay projection and HTTP handlers are the actual production functions.
"""

from __future__ import annotations

import argparse
import asyncio
import inspect
import json
import logging
import sys
from contextlib import suppress
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import NoReturn

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "contracts/src"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "senior_control/src"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cloud/src"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/src/senior_mapping"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/src/senior_perception"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/src/senior_motion_control"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/src/senior_sensor_ingress"))

import httpx
from cloud.application import create_app
from cloud.auth import hash_password
from cloud.config import CloudSettings
from cloud.diagnostics import DiagnosticAsyncQueue
from cloud.logs import LogRelay
from cloud.snapshots import SnapshotCache
from cloud.snapshots import snapshot_envelope as cloud_snapshot
from cloud.storage import Database as CloudDatabase
from pydantic import SecretStr
from senior_contracts.logs import LogDownloadRequest, LogQuery, LogQueryRequest
from senior_contracts.snapshot import ModuleFault, ModulePerformance, PerformancePayload
from senior_contracts.wire import (
    MapRefPayload,
    RobotPosePayload,
    ScanLayerPayload,
    ScanPointPayload,
    serialize_envelope,
)
from senior_contracts.workspace import (
    MapManifestPayload,
    MapManifestRequest,
    MapTilePayload,
    MapTileRequest,
)
from senior_mapping.workspace import WorkspaceGrid
from starlette.types import Message
from starlette.websockets import WebSocket
from vehicle_manager.agent.exported_workspace import WorkspaceReader
from vehicle_manager.agent.logs_wire import AgentLogHandler, CloudLogGrants
from vehicle_manager.agent.production_bindings import AgentLogConnection, VehicleLogService
from vehicle_manager.agent.snapshot_bindings import vehicle_frame
from vehicle_manager.agent.snapshots import RobotSnapshot
from vehicle_manager.agent.snapshots import snapshot_envelope as agent_snapshot
from vehicle_manager.settings.models import SettingsSnapshot, simulation_settings_profile
from vehicle_manager.storage.bindings import Database
from vehicle_manager.storage.domain_bindings import TaskStore, WaypointStore
from vehicle_manager.vehicle_logs.models import LogInput
from vehicle_manager.vehicle_logs.store import VehicleLogStore

from vehicle_core.map_messages import ActiveMapRequest, CatalogRequest, ManifestRequest, TileRequest
from vehicle_core.values import MapRef, Pose2D

ROOT = Path(__file__).resolve().parents[1]


class MemoryWebSocket:
    """ASGI transport only; no response data is synthesized here."""

    def __init__(self) -> None:
        self.incoming: asyncio.Queue[Message] = asyncio.Queue()
        self.outgoing: asyncio.Queue[Message] = asyncio.Queue()
        self.socket = WebSocket({"type": "websocket"}, self.incoming.get, self.outgoing.put)

    async def connect(self) -> None:
        await self.incoming.put({"type": "websocket.connect"})
        event = await asyncio.wait_for(self.outgoing.get(), 5)
        if event["type"] != "websocket.accept":
            raise RuntimeError("local log transport was rejected")

    async def send(self, text: str) -> None:
        await self.incoming.put({"type": "websocket.receive", "text": text})

    async def receive(self) -> str:
        event = await asyncio.wait_for(self.outgoing.get(), 5)
        if event["type"] != "websocket.send" or not isinstance(event.get("text"), str):
            raise RuntimeError("local log transport closed")
        return event["text"]

    def __aiter__(self):
        return self.iterate()

    async def iterate(self):
        while True:
            yield await self.receive()


def snapshot_example() -> object:
    ref = MapRef("fixture-map", 2)
    wire_ref = MapRefPayload(map_id=ref.map_id, reference_revision=ref.reference_revision)
    # Use the real typed runtime display projection and its diagnostic DTO field.
    ui = vehicle_frame(
        None,
        sequence=12,
        connected=True,
        task=None,
        manual=None,
        manual_enabled=False,
        tasks_enabled=False,
        runtime_enabled=True,
        safety_revisions=(4, 5),
        now=10.0,
    )
    ui.module_faults = {
        "camera": ModuleFault(
            module="camera", phase="starting", detail="", lost=0, component="capture"
        )
    }
    domain = RobotSnapshot(
        robot_id="fixture-robot",
        connected=True,
        localized=True,
        map_ref=ref,
        home=None,
        task_revision=2,
        execution_status="idle",
        collected_at=1000.0,
        home_revision=3,
        map_generation="generation",
        map_grid_id="grid",
        navigation_ready=True,
        robot_pose=RobotPosePayload(x=0.0, y=0.0, yaw=0.0),
        scan_points=(ScanPointPayload(x=1.0, y=2.0),),
        scan_layer=ScanLayerPayload(
            map_ref=wire_ref,
            map_generation="generation",
            backend_boot="boot",
            source_id="a" * 64,
            sequence=7,
            sampled_at=1000.0,
            expires_at=1000.4,
            remaining_s=0.4,
            hit_count=1,
            preview_count=1,
            display_mode="preview",
            valid=True,
        ),
        vehicle_ui=ui,
        mapping_protocol_version=2,
        performance=PerformancePayload(
            sequence=3,
            sampled_at=1000.0,
            interval_s=1.0,
            cpu_count=4,
            cpu_percent=12.5,
            memory_total_bytes=1024,
            memory_used_bytes=256,
            modules=[
                ModulePerformance(
                    name="mapping", status="running", cpu_percent=2.0, rss_bytes=64, process_count=1
                )
            ],
        ),
    )
    uplink = agent_snapshot(
        domain,
        robot_id=domain.robot_id,
        session_id="agent",
        connection_epoch=1,
        request_id="snapshot",
        seq=9,
        expires_at=1005.0,
    )
    cache = SnapshotCache(clock=lambda: 1000.0, monotonic=lambda: 10.0)
    cached = cache.store(uplink)
    if cached is None:
        raise RuntimeError("real cache rejected snapshot")
    downstream = cloud_snapshot(
        cached.snapshot,
        robot_id=domain.robot_id,
        session_id="cloud-cache",
        connection_epoch=1,
        request_id="snapshot",
        seq=cached.sequence,
        expires_at=1005.0,
        stale=cached.stale,
        last_synced_at=cached.last_synced_at,
    )
    return json.loads(serialize_envelope(downstream))


class UnavailableMaps:
    async def active(self, request: ActiveMapRequest) -> NoReturn:
        raise OSError("fixture has no live mapping IPC; use the actual owned export path")

    async def manifest(self, request: ManifestRequest) -> NoReturn:
        raise OSError("fixture has no live mapping IPC; use the actual owned export path")

    async def tile(self, request: TileRequest) -> NoReturn:
        raise OSError("fixture has no live mapping IPC; use the actual owned export path")

    async def catalog(self, request: CatalogRequest) -> NoReturn:
        raise OSError("fixture has no live mapping IPC; use the actual owned export path")


async def workspace_examples(directory: Path) -> dict[str, object]:
    grid = WorkspaceGrid(
        MapRef("fixture-map", 2),
        "grid",
        2,
        1,
        0.1,
        Pose2D(0.0, 0.0, 0.0),
        (0, 100),
        display_only=True,
    )
    async with Database(directory / "workspace.db") as database:
        tasks, waypoints = (
            TaskStore(database, robot_id="fixture-robot"),
            WaypointStore(database, robot_id="fixture-robot"),
        )
        await tasks.prepare()
        await waypoints.prepare()
        reader = WorkspaceReader(
            "fixture-robot", tasks, waypoints, UnavailableMaps(), exported_grid=grid
        )
        reference = MapRefPayload(map_id="fixture-map", reference_revision=2)
        manifest = MapManifestRequest(
            v=1,
            robot_id="fixture-robot",
            session_id="web",
            connection_epoch=1,
            request_id="manifest",
            seq=1,
            expires_at=1005.0,
            type="map.manifest",
            payload=MapManifestPayload(map_ref=reference),
        )
        tile = MapTileRequest(
            v=1,
            robot_id="fixture-robot",
            session_id="web",
            connection_epoch=1,
            request_id="tile",
            seq=2,
            expires_at=1005.0,
            type="map.tile",
            payload=MapTilePayload(map_ref=reference, grid_id="grid", tile_x=0, tile_y=0),
        )
        manifest_data = await reader.read(manifest)
        tile_data = await reader.read(tile)
        return {
            "manifest": manifest_data.model_dump(mode="json"),
            "tile": tile_data.model_dump(mode="json"),
        }


async def log_examples(directory: Path) -> dict[str, object]:
    profile = simulation_settings_profile()
    settings = SettingsSnapshot(driving=profile.driving_defaults, logging=profile.logging_defaults)
    grants = CloudLogGrants()
    relay = LogRelay(queue_factory=DiagnosticAsyncQueue)
    tasks: list[asyncio.Task] = []

    async def authorized() -> bool:
        return True

    async with VehicleLogStore(directory / "logs") as store:
        now = 0.0
        service = VehicleLogService(
            store, "fixture-robot", grants, lambda: settings, utc_now=lambda: now
        )
        await service.start()
        try:
            agent_socket = MemoryWebSocket()
            tasks.append(
                asyncio.create_task(relay.agent(agent_socket.socket, "fixture-robot", authorized))
            )
            await agent_socket.connect()
            tasks.append(
                asyncio.create_task(AgentLogConnection(service, grants).serve(agent_socket))
            )
            service.enqueue(LogInput("INFO", "agent", "expired fixture event", source_utc=0.0))
            await service.flush()
            await store.prune(500.0)
            now = 1000.0
            # A real oversized input produces a durable loss record; no gap JSON
            # or browser response is fabricated by this exporter.
            service.enqueue(
                LogInput("INFO", "agent", "oversized", detail="x" * 100_000, source_utc=1000.0)
            )
            handler = AgentLogHandler(service)
            record = logging.LogRecord(
                "vehicle_manager.agent", logging.INFO, "", 1, "actual Agent fixture event", (), None
            )
            record.created = 1000.0
            record.request_id = "fixture-request"
            handler.emit(record)
            await service.flush()

            async def operation(request: LogQueryRequest | LogDownloadRequest) -> object:
                peer = MemoryWebSocket()
                task = asyncio.create_task(relay.viewer(peer.socket, "fixture-robot", authorized))
                tasks.append(task)
                await peer.connect()
                await peer.send(request.model_dump_json())
                result = json.loads(await peer.receive())
                task.cancel()
                with suppress(asyncio.CancelledError):
                    await task
                return result

            query = LogQueryRequest(action="query", query=LogQuery(limit=1))
            page = await operation(query)
            # json.loads is an unknown boundary; narrowing reads the real cursor.
            if (
                not isinstance(page, dict)
                or not isinstance(page.get("data"), dict)
                or not isinstance(page["data"].get("next_cursor"), int)
            ):
                raise RuntimeError("actual Agent/relay returned invalid log data")
            download = LogDownloadRequest(
                action="download", query=LogQuery(after=page["data"]["next_cursor"])
            )
            return {
                "query": json.loads(query.model_dump_json()),
                "page": page,
                "download_query": json.loads(download.model_dump_json()),
                "download": await operation(download),
            }
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            relay.close_all()
            await service.close()


async def http_example(directory: Path) -> object:
    origin = "https://fixture.test"
    password = "local fixture password"
    async with CloudDatabase(directory / "cloud.db") as database:
        app = create_app(
            CloudSettings(secret=SecretStr("s" * 32)),
            database=database,
            admin_password_hash=hash_password(password),
            allowed_origins=(origin,),
        )
        async with app.router.lifespan_context(app):
            async with httpx.AsyncClient(
                transport=httpx.ASGITransport(app), base_url=origin, headers={"Origin": origin}
            ) as client:
                login = await client.post("/api/session", json={"password": password})
                login.raise_for_status()
                csrf = login.json()["csrf_token"]
                code = await client.post("/api/pairing-codes", headers={"X-CSRF-Token": csrf})
                code.raise_for_status()
                paired = await client.post(
                    "/api/devices/pair",
                    json={"code": code.json()["code"], "name": "Actual HTTP fixture robot"},
                )
                paired.raise_for_status()
                response = await client.get("/api/robots")
                response.raise_for_status()
                return response.json()


async def examples() -> dict[str, object]:
    sources = {
        name: str(Path(inspect.getfile(symbol)).resolve())
        for name, symbol in (
            ("serializer", serialize_envelope),
            ("agent_snapshot", agent_snapshot),
            ("cloud_snapshot", cloud_snapshot),
            ("workspace_reader", WorkspaceReader.read),
            ("workspace_grid", WorkspaceGrid),
            ("runtime_projection", vehicle_frame),
            ("agent_logs", AgentLogConnection.serve),
            ("relay_logs", LogRelay.agent),
            ("http_app", create_app),
        )
    }
    if any(not Path(path).is_relative_to(ROOT) for path in sources.values()):
        raise RuntimeError("example producer imported from outside this checkout")
    with TemporaryDirectory(prefix="message-examples-") as temporary:
        directory = Path(temporary)
        return {
            "source_root": str(ROOT),
            "sources": sources,
            "python": sys.version.split()[0],
            "snapshot": snapshot_example(),
            "workspace": await workspace_examples(directory),
            "logs": await log_examples(directory),
            "robots": await http_example(directory),
        }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    content = json.dumps(asyncio.run(examples()), ensure_ascii=False, sort_keys=True)
    if args.output:
        args.output.write_text(content + "\n")
    else:
        print(content)


if __name__ == "__main__":
    main()
