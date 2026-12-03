"""Own the real-vehicle ROS adapter and Agent, in Docker or a native service.

The shared sensor/fusion/safety stack and adapter are supervised together.
WHEELTEC chassis/IMU/lidar drivers share the motion launch lifecycle.
Map/localization remain externally managed.
The private stop endpoint also works through docker exec without stopping the container."""

import argparse
import asyncio
import fcntl
import json
import os
import signal
import sys
import tempfile
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

from pydantic import TypeAdapter, ValidationError
from senior_contracts.json_types import JsonObject
from senior_contracts.wire import (
    RecoveryModuleId,
)

from vehicle_core.control_messages import IdentityRequest, PingRequest, RosCallReply, RosCallRequest
from vehicle_core.ipc_models import IpcFailure, IpcSuccess
from vehicle_core.lifecycle_events import ResourceProcesses
from vehicle_core.module_recovery import AttemptPermit, RecoveryLedger, ServiceProgress
from vehicle_core.owned_processes import (
    OwnedCleanupBlocked,
    OwnedProcesses,
    ProcessDiscoveryUnproven,
    ProcessIdentity,
    descendant,
    identity,
    spawn_registered,
)
from vehicle_core.process_snapshot import (
    DIRECTORY_PREFIX,
    SHM,
    SNAPSHOT_NAME,
    SNAPSHOT_PATH,
    ProcessSnapshotCollector,
    ProcessSnapshotReader,
    ProcessSnapshotSource,
)
from vehicle_core.recovery_transport import (
    PROVIDER_TIMEOUT_S,
    SERVICE_PATH,
    SERVICE_RUN,
    ModuleRestartRequest,
    ModuleResultRequest,
    ModuleStatusRequest,
    ProviderReply,
    ProviderRequest,
    RecoveryIpcServer,
    peer_identity,
    provider_entry_allowed,
    recovery_codec,
)
from vehicle_core.service_messages import (
    CameraAcquireRequest,
    CameraReleaseRequest,
    CameraRenewRequest,
    ModuleRestartReply,
    ModuleResultReply,
    ModuleStatusReply,
    ServiceClient,
    ServiceStatusReply,
    ServiceStatusRequest,
    ServiceStopRequest,
    decode_service_request,
)
from vehicle_manager.agent.local_clients import LocalClient
from vehicle_manager.deployment import private_directory
from vehicle_manager.media.camera_demand import MODULE_IDS, CameraDemand
from vehicle_manager.platform_ports import ServicePorts
from vehicle_manager.profile import VehicleProfile

_JSON_OBJECT = TypeAdapter(JsonObject)


def _runtime_profile(root: Path) -> "VehicleProfile":
    values = json.loads((root / "config.json").read_bytes())
    if not isinstance(values, dict):
        raise ValueError("profile must be an object")
    # //Compatible: a bind-mounted config may contain the host's explicit data paths.
    configured_root = Path(values.get("control_dir") or root)
    if "control_dir" not in values and values.get("credentials"):
        configured_root = Path(values["credentials"]).parent
    for name, filename in (
        ("credentials", "device.json"),
        ("database", "agent.db"),
        ("socket", "agent.sock"),
    ):
        if name in values and Path(values[name]) != configured_root / filename:
            raise ValueError("data paths must stay in the control directory")
        values[name] = root / filename
    values["control_dir"] = root
    if values.get("project_dir") and not values.get("ros_setup"):
        values["ros_setup"] = Path(values["project_dir"]) / "ros2/install/setup.bash"
    for name in (
        "motion_profile",
        "safety_parameters",
        "navigation_reference",
        "navigation_parameters",
    ):
        if values.get(name):
            selected = Path(values[name])
            if not selected.is_absolute():
                values[name] = root / selected
            elif selected.is_relative_to(configured_root):
                values[name] = root / selected.relative_to(configured_root)
    return VehicleProfile.model_validate(values)


@dataclass
class _ProviderAttempt:
    provider: tuple[int, int, str]
    sequence: int
    epoch: int | None = None
    settled: bool = False


async def _wait_for_adapter(
    path: Path,
    robot_id: str,
    domain: int | None,
    adapter: asyncio.subprocess.Process,
    stopping: asyncio.Event,
    *,
    ports: ServicePorts,
) -> list[int] | None:
    deadline = asyncio.get_running_loop().time() + 35
    while not stopping.is_set():
        if adapter.returncode is not None:
            raise ValueError(
                "ROS adapter exited; check sourced ROS workspace and Python dependencies"
            )
        client = ports.client(path, timeout_ms=500)
        try:
            reply = await LocalClient(client).identity(IdentityRequest(v=1, robot_id=robot_id))
        except (ports.error, OSError):
            if asyncio.get_running_loop().time() >= deadline:
                raise ValueError(
                    "ROS adapter readiness timed out; check ROS workspace/dependencies"
                ) from None
            await asyncio.sleep(0.1)
        else:
            if not reply.ok:
                raise ValueError("ROS adapter robot identity mismatch")
            if domain is not None and (reply.ros_domain is None or reply.ros_domain != domain):
                raise ValueError("ROS adapter domain mismatch")
            identity = await ports.verify_adapter_peer(path, adapter.pid)
            ports.record(path, identity)
            if ports.identity(path) != identity:
                raise ValueError("ROS adapter socket changed during readiness")
            return identity
        finally:
            await client.close()
    return None


async def _terminate(process: asyncio.subprocess.Process | None, timeout: float) -> None:
    if process is None or process.returncode is not None:
        return
    try:
        process.terminate()
    except ProcessLookupError:
        pass
    try:
        await asyncio.wait_for(process.wait(), timeout)
    except asyncio.TimeoutError:
        try:
            process.kill()
        except ProcessLookupError:
            pass
        await process.wait()


async def _terminate_motion_stack(
    process: asyncio.subprocess.Process | None, *, group_grace: float = 2, budget: float = 12
) -> None:
    if process is None:
        return
    loop = asyncio.get_running_loop()
    deadline = loop.time() + budget
    # ros2 launch owns multiple required children. Signal the owned process
    # group so timeout escalation cannot leave an orphan actuator publisher.
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        await asyncio.wait_for(process.wait(), min(10, budget))
    except asyncio.TimeoutError:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        await process.wait()
    # A launcher can exit before its children. Its process group is still ours;
    # reap/stop survivors instead of leaving camera or actuator children behind.
    deadline = min(deadline, loop.time() + group_grace)
    while True:
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            return
        if asyncio.get_running_loop().time() >= deadline:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            return
        await asyncio.sleep(0.05)


async def supervise(
    root: Path,
    command: list[str],
    environment: dict[str, str],
    *,
    profile: "VehicleProfile | None" = None,
    ports: ServicePorts,
) -> int:
    private_directory(root)
    fd = os.open(root / ".agent-service.lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, "wb") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        stopping = asyncio.Event()
        process: asyncio.subprocess.Process | None = None
        agent_proof: ProcessIdentity | None = None
        adapter: asyncio.subprocess.Process | None = None
        motion_stack: asyncio.subprocess.Process | None = None
        camera_ready = asyncio.Event()
        camera_ready.set()
        recovery = RecoveryLedger(
            root / "module-recovery.json", run_id=uuid.uuid4().hex, tolerate_corruption=True
        )
        recovery.begin_resource_tracking()
        recovery_lock = asyncio.Lock()
        provider_owners: dict[str, tuple[int, int, str, int]] = {}
        # One high-water sequence per module prevents late/replayed undelivered
        # requests from granting after their cancellation was acknowledged.
        provider_attempts: dict[str, _ProviderAttempt] = {}
        mapping_owner: tuple[int, int, str, int] | None = None
        mapping_token = 0
        mapping_delivery: asyncio.Future[int] | None = None
        mapping_response: asyncio.Future[None] | None = None
        mapping_failed = False

        def clear_mapping_probe() -> None:
            nonlocal mapping_owner, mapping_delivery, mapping_response, mapping_failed
            mapping_owner = None
            if mapping_delivery is not None and not mapping_delivery.done():
                mapping_delivery.set_result(0)
            if mapping_response is not None and not mapping_response.done():
                mapping_response.set_result(None)
            mapping_delivery = mapping_response = None
            mapping_failed = False

        async def check_mapping_owner() -> None:
            nonlocal mapping_token, mapping_response, mapping_failed
            prior = provider_owners.get("mapping_runtime")
            if (
                prior is None
                or prior != mapping_owner
                or mapping_failed
                or mapping_response is not None
                or process is None
                or process.returncode is not None
                or stopping.is_set()
            ):
                return
            owner = f"{prior[0]}:{prior[1]}:{prior[2]}"
            if not recovery.owner_active(
                "mapping_runtime", owner, prior[3]
            ) or not recovery.probe_required("mapping_runtime", owner, now=time.monotonic()):
                return
            baseline = recovery.progress("mapping_runtime")
            mapping_token = mapping_token % (2**53 - 1) + 1
            response = mapping_response = asyncio.get_running_loop().create_future()
            if mapping_delivery is not None and not mapping_delivery.done():
                mapping_delivery.set_result(mapping_token)
            try:
                await asyncio.wait_for(asyncio.shield(response), PROVIDER_TIMEOUT_S)
            except asyncio.TimeoutError:
                async with recovery_lock:
                    if (
                        not response.done()
                        and not stopping.is_set()
                        and process.returncode is None
                        and prior == mapping_owner == provider_owners.get("mapping_runtime")
                        and recovery.owner_active("mapping_runtime", owner, prior[3])
                        and recovery.progress("mapping_runtime") is baseline
                    ):
                        mapping_failed = True
                        if mapping_delivery is not None and not mapping_delivery.done():
                            mapping_delivery.set_result(0)
            finally:
                if mapping_response is response:
                    mapping_response = None
                if not response.done():
                    response.cancel()

        async def supervise_mapping() -> None:
            while not stopping.is_set():
                await check_mapping_owner()
                await asyncio.sleep(0.1)

        group_roots: dict[str, int] = {}
        group_proofs: dict[str, ProcessIdentity] = {}
        group_tasks: list[asyncio.Task[None]] = []
        environment = {
            **environment,
            SERVICE_PATH: str(root / "service.sock"),
            SERVICE_RUN: recovery.run_id,
        }
        adapter_identity: list[int] | None = None
        learning_cleaned = False
        robot_id = (
            ports.read_credentials(root / "device.json").robot_id if profile is not None else ""
        )
        environment = ports.start_environment(environment, root)
        learning_service = ports.learning(Path(environment["SENIOR_STARTUP_LEARNING_CLAIM"]))
        if profile is not None:
            for key in tuple(environment):
                if key.startswith("SENIOR_SIMULATION_") or key.startswith("SENIOR_MOTION_CORE_"):
                    environment.pop(key)
            environment["ROS_LOCALHOST_ONLY"] = "0"
            environment["SENIOR_VERIFIED_ADAPTER_RUN"] = Path(
                environment["SENIOR_STARTUP_LEARNING_CLAIM"]
            ).name
        environment.update(ROS_HOME=str(root / "ros-home"), ROS_LOG_DIR=str(root / "ros-log"))
        environment.pop("SENIOR_EXPECTED_ROS_DOMAIN", None)
        if profile is not None and profile.ros_domain is not None:
            environment["SENIOR_EXPECTED_ROS_DOMAIN"] = str(profile.ros_domain)
            environment["ROS_DOMAIN_ID"] = str(profile.ros_domain)
        events = ports.events() if profile is not None else None
        snapshots: ProcessSnapshotSource | None = None

        def registered_root(pid: int, module: RecoveryModuleId) -> ProcessIdentity:
            # The pre-exec proof survives fast exit and cannot bind a recycled PID.
            matches = [
                row
                for row in recovery.resources_for((module,))
                if row.pid == pid and row.service_run_id == recovery.run_id
            ]
            if len(matches) != 1:
                raise OwnedCleanupBlocked("registered owner birth unproven")
            row = matches[0]
            return ProcessIdentity(row.pid, row.birth, os.getpid(), row.uid, group=row.group)

        async def record_tree(
            tree: OwnedProcesses, module: RecoveryModuleId, known: set[tuple[int, int]]
        ) -> None:
            tree.discover()
            for proof in tuple(tree.members.values()):
                key = proof.pid, proof.birth
                if key in known:
                    continue
                try:
                    current = identity(proof.pid)
                except (FileNotFoundError, ProcessLookupError):
                    # Preserve the observed lifetime if the child exits before
                    # registration. Cleanup still checks the live birth and group.
                    current = proof
                if current.birth != proof.birth or current.uid != proof.uid or current.zombie:
                    known.add(key)
                    continue
                await asyncio.to_thread(
                    recovery.register_resource,
                    module,
                    current.pid,
                    current.birth,
                    current.uid,
                    current.group,
                )
                known.add(key)

        async def probe_target(module: RecoveryModuleId) -> bool | None:
            # Only the registered adapter may carry a request to a target ROS service.
            # If that carrier is unavailable, do not blame every downstream target.
            if adapter is None or adapter.returncode is not None or adapter_identity is None:
                return None
            carrier = adapter
            expected = tuple(adapter_identity)
            path = root / "agent.sock"
            try:
                current = await ports.verify_adapter_peer(path, carrier.pid)
            except (ports.error, OSError, ValueError, asyncio.TimeoutError):
                return None
            if tuple(current) != expected:
                return None

            def current_carrier() -> bool:
                try:
                    return (
                        adapter is carrier
                        and carrier.returncode is None
                        and tuple(ports.identity(path)) == expected
                    )
                except (OSError, ValueError):
                    return False

            client = ports.client(path, timeout_ms=800)
            try:
                local = LocalClient(client)
                result = (
                    await local.ping(PingRequest(v=1))
                    if module == "adapter"
                    else await local.ros_call(RosCallRequest(v=1, name=module))
                )
                if not current_carrier():
                    return None
                if isinstance(result, IpcFailure):
                    return None
                if module == "adapter":
                    return True
                if isinstance(result, RosCallReply) and isinstance(result.result, bool):
                    return result.result
                return None
            except (ports.error, OSError, ValueError):
                # A missing carrier reply does not identify a downstream fault.
                return False if module == "adapter" and current_carrier() else None
            finally:
                await client.close()

        camera_trees: dict[int, OwnedProcesses] = {}
        camera_watchers: dict[int, asyncio.Task[None]] = {}
        camera_modules: dict[int, RecoveryModuleId] = {}
        video_resources = ResourceProcesses("video", events.writer if events else None)

        async def start_camera(component: str) -> asyncio.subprocess.Process:
            assert profile is not None and events is not None
            events.report("camera", "starting", component=component)
            module = MODULE_IDS[component]
            arguments = {} if component == "capture" else {"component": component}
            try:
                child = await spawn_registered(
                    ports.camera_command(profile, robot_id, **arguments),
                    events.child_environment(
                        {
                            **environment,
                            "SENIOR_RECOVERY_BOUNDARY": "camera",
                            "SENIOR_RECOVERY_RESOURCE_MODULE": module,
                        }
                    ),
                    module=module,
                    registrar=recovery,
                    pass_fds=(events.writer,),
                )
            except (OSError, ValueError) as exc:
                events.report("camera", "unavailable", str(exc))
                raise
            camera_modules[child.pid] = module
            video_resources.started(child.pid)
            if sys.platform == "linux":
                try:
                    proof = registered_root(child.pid, module)
                    tree = OwnedProcesses(
                        proof, run_id=recovery.run_id, lease=f"camera:{component}"
                    )
                    tree.source = snapshots
                except (OSError, ValueError, IndexError) as exc:
                    raise OwnedCleanupBlocked("camera owner birth unproven") from exc
                camera_trees[child.pid] = tree

                async def observe_tree() -> None:
                    known = {(proof.pid, proof.birth)}
                    while child.returncode is None:
                        await record_tree(tree, module, known)
                        await asyncio.sleep(0.05)

                camera_watchers[child.pid] = asyncio.create_task(observe_tree())
            return child

        async def stop_camera(child: asyncio.subprocess.Process) -> None:
            tree = camera_trees.get(child.pid)
            if tree is not None:
                target = camera_modules.get(child.pid)
                if target is not None:
                    for resource in recovery.resources_for((target,)):
                        tree.include(resource.pid, resource.birth, resource.uid)
                await tree.stop()
                await child.wait()
            elif sys.platform == "linux":
                raise OwnedCleanupBlocked("camera tree is not registered")
            else:
                # //Compatible: portable process fixtures do not model Linux birth IDs.
                await ports.terminate_motion_stack(child, group_grace=6, budget=10)
            watcher = camera_watchers.pop(child.pid, None)
            if watcher is not None:
                watcher.cancel()
                await asyncio.gather(watcher, return_exceptions=True)
            module = camera_modules.get(child.pid)
            if module is not None:
                await asyncio.to_thread(recovery.release_resources, module)
            camera_trees.pop(child.pid, None)
            camera_modules.pop(child.pid, None)
            video_resources.exited(child.pid)

        camera = CameraDemand(
            start=start_camera,
            stop=stop_camera,
            ready=camera_ready,
            recovery=recovery,
            probe=probe_target,
        )

        async def handle_base(value: object) -> IpcSuccess | IpcFailure:
            try:
                raw = _JSON_OBJECT.validate_python(value)
            except ValidationError:
                return IpcFailure(v=1, error="unsupported")
            kind = raw.get("type")
            if isinstance(kind, str) and kind.startswith("camera.") and profile is None:
                return IpcFailure(v=1, error="unsupported")
            request = decode_service_request(raw)
            if isinstance(request, IpcFailure):
                return request
            if isinstance(
                request, (CameraAcquireRequest, CameraRenewRequest, CameraReleaseRequest)
            ):
                if profile is None:
                    return IpcFailure(v=1, error="unsupported")
                return camera.lease(request)
            if isinstance(request, ServiceStatusRequest):
                return ServiceStatusReply(
                    v=1, running=process is not None and process.returncode is None
                )
            if isinstance(request, ServiceStopRequest):
                stopping.set()
                return IpcSuccess(v=1)
            return IpcFailure(v=1, error="unsupported")

        provider_probes: set[RecoveryModuleId] = set()

        async def handle(value: object) -> IpcSuccess | IpcFailure | ProviderReply:
            nonlocal mapping_owner, mapping_delivery, mapping_failed
            try:
                request = _JSON_OBJECT.validate_python(value)
            except ValidationError:
                return IpcFailure(v=1, error="unsupported")
            kind = request.get("type")
            if not isinstance(kind, str):
                return IpcFailure(v=1, error="unsupported")
            if kind == "module.provider":
                body = ProviderRequest.model_validate(request)
                peer = peer_identity()
                if body.service_run_id != recovery.run_id:
                    raise ValueError("stale provider run")
                if body.action in {"owned", "owned.release"}:

                    def belongs(root: ProcessIdentity | None) -> bool:
                        if root is None:
                            return False
                        try:
                            current = identity(root.pid)
                        except (OSError, ValueError, IndexError):
                            return False
                        return (
                            current.birth == root.birth
                            and current.uid == root.uid
                            and descendant(peer.pid, root.pid)
                        )

                    allowed = any(
                        body.module_id == name and belongs(group_proofs.get(name))
                        for name in group_roots
                    ) or any(
                        body.module_id == target and belongs(camera_trees[root_pid].root)
                        for root_pid, target in camera_modules.items()
                        if root_pid in camera_trees
                    )
                    if not allowed or body.resource is None:
                        raise ValueError("unapproved resource owner")
                    if body.action == "owned.release":
                        if not body.cleanup_proven:
                            raise ValueError("cleanup proof missing")
                        await asyncio.to_thread(
                            recovery.release_resource,
                            body.module_id,
                            body.resource.pid,
                            body.resource.birth,
                        )
                        return ProviderReply(ok=True)
                    proof = identity(body.resource.pid)
                    if (
                        proof.birth != body.resource.birth
                        or proof.uid != peer.uid
                        or not descendant(proof.pid, peer.pid)
                        or os.getpgid(proof.pid) != body.resource.group
                    ):
                        raise ValueError("foreign resource proof")
                    await asyncio.to_thread(
                        recovery.register_resource,
                        body.module_id,
                        proof.pid,
                        proof.birth,
                        proof.uid,
                        body.resource.group,
                    )
                    return ProviderReply(ok=True)
                role = (
                    "adapter"
                    if body.module_id in {"motion_receiver", "adapter"}
                    else "motion_stack"
                    if body.module_id in {"chassis_driver", "lidar_driver", "sensor_receiver"}
                    else "agent"
                )
                if role != "agent" and sys.platform == "linux":
                    registered = group_proofs.get(role)
                    if registered is None or identity(registered.pid).birth != registered.birth:
                        raise ValueError("provider root lifetime changed")
                ancestor = process.pid if role == "agent" and process else group_roots.get(role)
                if (
                    ancestor is None
                    or not descendant(peer.pid, ancestor)
                    or (role == "agent" and peer.pid != ancestor)
                    or (
                        role == "agent"
                        and sys.platform == "linux"
                        and (
                            agent_proof is None
                            or peer.birth != agent_proof.birth
                            or peer.uid != agent_proof.uid
                        )
                    )
                ):
                    raise ValueError("foreign recovery provider")
                if role != "agent" and not provider_entry_allowed(body.module_id, peer):
                    raise ValueError("unapproved recovery provider entry")
                if role == "agent" and body.module_id != "mapping_runtime":
                    raise ValueError("unapproved provider module")
                owner = f"{peer.pid}:{peer.birth}:{body.claim}"
                if body.action == "probe.wait":
                    if body.module_id != "mapping_runtime":
                        raise ValueError("unapproved probe listener")
                    prior = provider_owners.get(body.module_id)
                    binding = (peer.pid, peer.birth, body.claim, body.owner_epoch)
                    if prior != binding or not recovery.owner_active(
                        body.module_id, owner, binding[3]
                    ):
                        raise ValueError("stale probe listener")
                    if mapping_owner != binding:
                        clear_mapping_probe()
                        mapping_owner = binding
                    if mapping_failed:
                        return ProviderReply(ok=True, probe_failed=True)
                    if mapping_response is not None and not mapping_response.done():
                        return ProviderReply(ok=True, probe_token=mapping_token)
                    if mapping_delivery is not None and not mapping_delivery.done():
                        return ProviderReply(ok=False, error="probe listener already pending")
                    delivery = mapping_delivery = asyncio.get_running_loop().create_future()
                    try:
                        # Leave room for framing within the existing provider RPC deadline.
                        token = await asyncio.wait_for(
                            asyncio.shield(delivery), PROVIDER_TIMEOUT_S / 2
                        )
                        return ProviderReply(
                            ok=True, probe_token=token, probe_failed=mapping_failed
                        )
                    except asyncio.TimeoutError:
                        return ProviderReply(ok=True)
                    finally:
                        if mapping_delivery is delivery:
                            mapping_delivery = None
                        if not delivery.done():
                            delivery.cancel()
                if body.action == "progress":
                    async with recovery_lock:
                        if body.module_id != "adapter" or not recovery.owner_active(
                            "adapter", "service:adapter", body.owner_epoch
                        ):
                            raise ValueError("stale group progress")
                        await asyncio.to_thread(
                            recovery.healthy,
                            "adapter",
                            "service:adapter",
                            now=time.monotonic(),
                            reported_at=body.reported_at,
                            sequence=body.sequence,
                        )
                    return ProviderReply(ok=True)
                if body.action == "poll":
                    binding = (peer.pid, peer.birth, body.claim, body.owner_epoch)
                    if body.module_id not in {"chassis_driver", "lidar_driver"}:
                        raise ValueError("unapproved driver poll")
                    if provider_owners.get(body.module_id) != binding or not recovery.owner_active(
                        body.module_id, owner, body.owner_epoch
                    ):
                        raise ValueError("stale provider epoch")
                    baseline = recovery.progress(body.module_id)
                    required = recovery.probe_required(body.module_id, owner, now=time.monotonic())
                    # An initial positive service response is a real ready event;
                    # absent SDK startup response alone is not a failure.
                    if (required or baseline is None) and body.module_id not in provider_probes:
                        provider_probes.add(body.module_id)
                        try:
                            responsive = await probe_target(body.module_id)
                            async with recovery_lock:
                                if provider_owners.get(
                                    body.module_id
                                ) != binding or not recovery.owner_active(
                                    body.module_id, owner, body.owner_epoch
                                ):
                                    raise ValueError("provider changed during probe")
                                if recovery.progress(body.module_id) is not baseline:
                                    return ProviderReply(ok=True)
                                if responsive:
                                    recovery.confirmed_response(
                                        body.module_id, owner, now=time.monotonic()
                                    )
                                return ProviderReply(
                                    ok=True, probe_failed=required and responsive is False
                                )
                        finally:
                            provider_probes.discard(body.module_id)
                    return ProviderReply(ok=True)
                async with recovery_lock:
                    prior = provider_owners.get(body.module_id)
                    if prior is not None and prior[:3] != (peer.pid, peer.birth, body.claim):
                        try:
                            old = identity(prior[0])
                        except FileNotFoundError:
                            old = None
                        if old is not None and old.birth == prior[1] and not old.zombie:
                            raise ValueError("old provider remains alive")
                    actor = (peer.pid, peer.birth, body.claim)
                    last_attempt = provider_attempts.get(body.module_id)
                    if body.action == "settle":
                        if body.attempt_sequence == 0:
                            raise ValueError("attempt sequence missing")
                        if last_attempt is not None and last_attempt.provider != actor:
                            raise ValueError("foreign attempt settlement")
                        if (
                            last_attempt is not None
                            and body.attempt_sequence < last_attempt.sequence
                        ):
                            return ProviderReply(ok=True)
                        if last_attempt is None or body.attempt_sequence > last_attempt.sequence:
                            if last_attempt is not None and not last_attempt.settled:
                                raise ValueError("another attempt remains active")
                            # The original RPC may not have reached its lock yet.
                            # Tombstone its sequence before acknowledging settlement.
                            last_attempt = _ProviderAttempt(
                                actor, body.attempt_sequence, settled=True
                            )
                            provider_attempts[body.module_id] = last_attempt
                        elif not last_attempt.settled:
                            if prior != (*actor, last_attempt.epoch):
                                raise ValueError("stale attempt settlement")
                            if recovery.resources_for((body.module_id,)):
                                raise ValueError("attempt already owns resources")
                            state = recovery.state(body.module_id)
                            if state.owner_epoch != last_attempt.epoch or state.phase != "starting":
                                raise ValueError("attempt already in use")
                            await asyncio.to_thread(
                                recovery.failed,
                                body.module_id,
                                owner,
                                "permit not delivered",
                                now=time.monotonic(),
                                cleanup_proven=True,
                            )
                            last_attempt.settled = True
                        state = recovery.state(body.module_id)
                        return ProviderReply(
                            ok=True,
                            permit=AttemptPermit(
                                allowed=False,
                                service_run_id=recovery.run_id,
                                owner_epoch=state.owner_epoch,
                                state_revision=state.state_revision,
                            ),
                        )
                    if body.action == "claim":
                        if prior is None or prior[:3] != (peer.pid, peer.birth, body.claim):
                            return ProviderReply(ok=False, error="unknown provider claim")
                        state = recovery.state(body.module_id)
                        return ProviderReply(
                            ok=True,
                            permit=AttemptPermit(
                                allowed=False,
                                service_run_id=recovery.run_id,
                                owner_epoch=prior[3],
                                state_revision=state.state_revision,
                            ),
                        )
                    if body.action == "waiting" and body.module_id == "mapping_runtime":
                        await asyncio.to_thread(recovery.waiting, body.module_id, body.reason)
                        return ProviderReply(ok=True)
                    if body.action == "attempt":
                        if body.attempt_sequence == 0:
                            raise ValueError("attempt sequence missing")
                        if (
                            last_attempt is not None
                            and last_attempt.provider == actor
                            and (
                                body.attempt_sequence <= last_attempt.sequence
                                or not last_attempt.settled
                            )
                        ):
                            state = recovery.state(body.module_id)
                            return ProviderReply(
                                ok=True,
                                permit=AttemptPermit(
                                    allowed=False,
                                    service_run_id=recovery.run_id,
                                    owner_epoch=state.owner_epoch,
                                    state_revision=state.state_revision,
                                ),
                            )
                        last_attempt = _ProviderAttempt(actor, body.attempt_sequence)
                        provider_attempts[body.module_id] = last_attempt
                        permit = await asyncio.to_thread(
                            recovery.attempt, body.module_id, owner, now=time.monotonic()
                        )
                        last_attempt.epoch = permit.owner_epoch if permit.allowed else None
                        last_attempt.settled = not permit.allowed
                        if permit.allowed:
                            if body.module_id == "mapping_runtime":
                                clear_mapping_probe()
                            provider_owners[body.module_id] = (
                                peer.pid,
                                peer.birth,
                                body.claim,
                                permit.owner_epoch,
                            )
                        return ProviderReply(ok=True, permit=permit)
                    if prior != (peer.pid, peer.birth, body.claim, body.owner_epoch):
                        raise ValueError("stale provider epoch")
                    if body.module_id == "mapping_runtime" and body.action in {"failed", "retire"}:
                        clear_mapping_probe()
                    if body.action == "resource":
                        if body.resource is None:
                            raise ValueError("resource proof missing")
                        proof = identity(body.resource.pid)
                        if (
                            proof.birth != body.resource.birth
                            or proof.uid != peer.uid
                            or not descendant(proof.pid, peer.pid)
                            or os.getpgid(proof.pid) != body.resource.group
                        ):
                            raise ValueError("foreign resource proof")
                        await asyncio.to_thread(
                            recovery.register_resource,
                            body.module_id,
                            proof.pid,
                            proof.birth,
                            proof.uid,
                            body.resource.group,
                        )
                    elif body.action == "release":
                        if not body.cleanup_proven:
                            raise ValueError("cleanup proof missing")
                        await asyncio.to_thread(recovery.release_resources, body.module_id)
                    elif body.action == "failed":
                        await asyncio.to_thread(
                            recovery.failed,
                            body.module_id,
                            owner,
                            body.reason,
                            now=time.monotonic(),
                            cleanup_proven=body.cleanup_proven,
                            permanent=body.permanent,
                            automatic=body.automatic_replay,
                        )
                    elif body.action == "retire":
                        await asyncio.to_thread(recovery.idle, body.module_id, owner, body.reason)
                    elif body.action == "ready":
                        recovery.ready(body.module_id, owner, now=time.monotonic())
                    elif body.action == "responsive":
                        if body.module_id != "sensor_receiver":
                            raise ValueError("unapproved loop response")
                        recovery.confirmed_response(body.module_id, owner, now=time.monotonic())
                    elif body.action == "health":
                        previous_progress = recovery.progress(body.module_id)
                        confirms_probe = (
                            body.module_id == "mapping_runtime"
                            and mapping_owner == prior
                            and mapping_response is not None
                            and not mapping_response.done()
                            and body.probe_token == mapping_token
                        )
                        await asyncio.to_thread(
                            recovery.healthy,
                            body.module_id,
                            owner,
                            now=time.monotonic(),
                            reported_at=body.reported_at,
                            sequence=body.sequence,
                            confirms_probe=confirms_probe,
                        )
                        if body.module_id == "mapping_runtime" and mapping_owner == prior:
                            if recovery.progress(body.module_id) is not previous_progress:
                                mapping_failed = False
                                if mapping_response is not None and not mapping_response.done():
                                    # A fresh report from this same owner also ends the probe.
                                    mapping_response.set_result(None)
                        if body.sources:
                            if body.module_id not in {"sensor_receiver", "motion_receiver"}:
                                raise ValueError("unapproved source reports")
                            for source in body.sources:
                                if (body.module_id == "sensor_receiver") != (
                                    source.module_id in {"chassis_driver", "lidar_driver"}
                                ):
                                    raise ValueError("unapproved source report")
                                recovery.observed(
                                    source.module_id,
                                    now=time.monotonic(),
                                    reported_at=source.reported_at,
                                    sequence=source.sequence,
                                )
                    else:
                        await asyncio.to_thread(recovery.waiting, body.module_id, body.reason)
                    if body.action in {"failed", "retire"} and last_attempt is not None:
                        last_attempt.settled = True
                return ProviderReply(ok=True)
            if kind.startswith("module."):
                peer = peer_identity()
                if (
                    process is None
                    or peer.pid != process.pid
                    or (
                        sys.platform == "linux"
                        and (
                            agent_proof is None
                            or peer.birth != agent_proof.birth
                            or peer.uid != agent_proof.uid
                        )
                    )
                ):
                    raise ValueError("only current management Agent may restart modules")
                async with recovery_lock:
                    if kind == "module.camera.frame":
                        frame = ProviderRequest.model_validate(request)
                        if (
                            frame.module_id
                            not in {"camera_capture", "camera_jpeg", "camera_depth_compressed"}
                            or frame.service_run_id != recovery.run_id
                        ):
                            raise ValueError("stale camera frame")
                        component = {
                            "camera_capture": "capture",
                            "camera_jpeg": "jpeg",
                            "camera_depth_compressed": "depth_compressed",
                        }[frame.module_id]
                        camera.record_frame(
                            frame.reported_at,
                            frame.sequence,
                            component,
                            owner_epoch=frame.owner_epoch,
                        )
                        return IpcSuccess(v=1)
                    if kind == "module.status":
                        ModuleStatusRequest.model_validate(request)
                        return ModuleStatusReply(v=1, data=recovery.snapshot())
                    if kind == "module.restart":
                        command = ModuleRestartRequest.model_validate(request)
                        receipt = await asyncio.to_thread(recovery.restart, command.body)
                        return ModuleRestartReply(v=1, data=receipt)
                    if kind == "module.restart.status":
                        query = ModuleResultRequest.model_validate(request)
                        return ModuleResultReply(v=1, data=recovery.result(query.restart_id))
                    raise ValueError("unsupported recovery command")
            if kind.startswith("camera.") and profile is not None:
                peer = peer_identity()
                if (
                    process is None
                    or peer.pid != process.pid
                    or (
                        sys.platform == "linux"
                        and (
                            agent_proof is None
                            or peer.birth != agent_proof.birth
                            or peer.uid != agent_proof.uid
                        )
                    )
                ):
                    raise ValueError("camera demand belongs to the current Agent run")
                return await handle_base(request)
            if kind == "status":
                return ServiceStatusReply(
                    v=1, running=process is not None and process.returncode is None
                )
            if kind == "stop":
                stopping.set()
                return IpcSuccess(v=1)
            return IpcFailure(v=1, error="unsupported")

        # The recovery codec binds actual Linux peer proof around the typed owner.
        # //Compatible: profile=None keeps the injected basic service test boundary.
        server = (
            RecoveryIpcServer(
                root / "service.sock", recovery_handler=handle, replace_existing=False
            )
            if profile is not None
            else ports.server(root / "service.sock", recovery_codec(handle), replace_existing=False)
        )
        loop = asyncio.get_running_loop()
        signals = (signal.SIGINT, signal.SIGTERM)
        waiters: dict[asyncio.Task[int] | asyncio.Task[bool] | asyncio.Task[None], str] = {}
        startup: asyncio.Task[None] | None = None

        def watch(child: asyncio.subprocess.Process, name: str) -> None:
            waiters[asyncio.create_task(child.wait())] = name

        async def supervise_group(name: str) -> None:
            nonlocal adapter, motion_stack, adapter_identity, learning_cleaned
            assert profile is not None and events is not None
            module: RecoveryModuleId = "adapter" if name == "adapter" else "motion_stack"
            scope: tuple[RecoveryModuleId, ...] = (
                ("adapter", "motion_receiver", "mapping_runtime")
                if name == "adapter"
                else ("motion_stack", "chassis_driver", "lidar_driver", "sensor_receiver")
            )
            owner = f"service:{name}"
            event_name = "motion" if name == "motion_stack" else name
            while not stopping.is_set():
                ready = await asyncio.to_thread(recovery.scope_ready, scope, now=time.monotonic())
                if not ready:
                    await asyncio.sleep(1)
                    continue
                async with recovery_lock:
                    permit = await asyncio.to_thread(
                        recovery.attempt, module, owner, now=time.monotonic()
                    )
                if not permit.allowed:
                    try:
                        await asyncio.wait_for(stopping.wait(), 1)
                    except asyncio.TimeoutError:
                        pass
                    continue
                child = None
                owned = None
                target_probe: asyncio.Task[bool | None] | None = None
                probe_baseline: ServiceProgress | None = None
                reason = "process exited"
                permanent = False
                start_blocked = False
                discovery_unproven = False
                known: set[tuple[int, int]] = set()
                try:
                    if name == "adapter":
                        await ports.prepare_socket(root / "agent.sock")
                    child = await spawn_registered(
                        ports.adapter_command(profile, robot_id)
                        if name == "adapter"
                        else ports.motion_command(profile, robot_id),
                        events.child_environment(
                            {
                                **environment,
                                "SENIOR_RECOVERY_BOUNDARY": name,
                                "SENIOR_RECOVERY_RESOURCE_MODULE": module,
                                "SENIOR_RECOVERY_GROUP_EPOCH": str(permit.owner_epoch),
                            }
                        ),
                        module=module,
                        registrar=recovery,
                        pass_fds=(events.writer,),
                    )
                    group_roots[name] = child.pid
                    if sys.platform == "linux":
                        proof = registered_root(child.pid, module)
                        group_proofs[name] = proof
                        owned = OwnedProcesses(proof, run_id=recovery.run_id, lease=name)
                        owned.source = snapshots
                        known.add((proof.pid, proof.birth))
                    if name == "adapter":
                        adapter = child
                        adapter_identity = await ports.wait_for_adapter(
                            root / "agent.sock", robot_id, profile.ros_domain, child, stopping
                        )
                        if adapter_identity is not None:
                            ports.record(
                                root / "agent.sock",
                                adapter_identity,
                                run_id=environment["SENIOR_VERIFIED_ADAPTER_RUN"],
                            )
                            if (
                                not learning_cleaned
                                and not stopping.is_set()
                                and process is not None
                                and process.returncode is None
                                and child.returncode is None
                            ):
                                learning_cleaned = True
                                # Keep cleanup inside the service lock and this
                                # verified live run; no background thread outlives it.
                                ports.cleanup_learning(
                                    root,
                                    environment["SENIOR_STARTUP_LEARNING_CLAIM"],
                                    peer_lock_name=".senior-simulator.lock",
                                )
                        if adapter_identity is not None:
                            recovery.ready(module, owner, now=time.monotonic())
                        camera_ready.set()
                    else:
                        motion_stack = child
                    while child.returncode is None and not stopping.is_set():
                        if owned is not None:
                            await record_tree(owned, module, known)
                        baseline = recovery.progress(module)
                        if target_probe is None and (
                            baseline is None
                            or recovery.probe_required(module, owner, now=time.monotonic())
                        ):
                            probe_baseline = baseline
                            target_probe = asyncio.create_task(probe_target(module))
                        elif target_probe is not None and target_probe.done():
                            responsive = target_probe.result()
                            target_probe = None
                            if (
                                baseline is probe_baseline
                                and not stopping.is_set()
                                and child.returncode is None
                                and recovery.owner_active(module, owner, permit.owner_epoch)
                            ):
                                if responsive:
                                    recovery.confirmed_response(module, owner, now=time.monotonic())
                                elif baseline is not None and responsive is False:
                                    reason = "service did not respond"
                                    break
                        await asyncio.sleep(0.1)
                    if not stopping.is_set():
                        events.report(event_name, "exited", returncode=child.returncode)
                except OwnedCleanupBlocked as exc:
                    start_blocked = True
                    reason = str(exc)
                    events.report(event_name, "cleanup_blocked", reason)
                except (OSError, ValueError, ports.error) as exc:
                    reason = str(exc)
                    permanent = isinstance(exc, ValueError) and "identity" in str(exc)
                    events.report(event_name, "unavailable", reason)
                finally:
                    if target_probe is not None:
                        target_probe.cancel()
                        await asyncio.gather(target_probe, return_exceptions=True)
                    if name == "adapter":
                        clear_mapping_probe()
                    cleanup = False
                    try:
                        if start_blocked:
                            raise OwnedCleanupBlocked("unproven bootstrap cleanup")
                        if owned is not None:
                            try:
                                # Readiness can end before the first supervisor iteration.
                                await record_tree(owned, module, known)
                            finally:
                                for resource in recovery.resources_for(scope):
                                    owned.include(resource.pid, resource.birth, resource.uid)
                                await owned.stop()
                            assert child is not None
                            await child.wait()
                        elif sys.platform == "linux" and child is not None:
                            raise OwnedCleanupBlocked("group owner birth unproven")
                        else:
                            # //Compatible: portable fixtures retain their injected stop hook.
                            await ports.terminate_motion_stack(child)
                        cleanup = child is None or child.returncode is not None
                        if cleanup:
                            for target in scope:
                                await asyncio.to_thread(recovery.release_resources, target)
                    except (OSError, RuntimeError, ValueError, IndexError) as exc:
                        discovery_unproven = isinstance(exc, ProcessDiscoveryUnproven)
                        if discovery_unproven:
                            reason = "process discovery gap"
                        events.report(event_name, "cleanup_blocked")
                    async with recovery_lock:
                        dependents: tuple[RecoveryModuleId, ...] = (
                            ("motion_receiver", "mapping_runtime")
                            if name == "adapter"
                            else ("chassis_driver", "lidar_driver", "sensor_receiver")
                        )
                        for dependent in dependents:
                            await asyncio.to_thread(
                                recovery.provider_lost, dependent, cleanup_proven=cleanup
                            )
                    group_roots.pop(name, None)
                    group_proofs.pop(name, None)
                    if name == "adapter":
                        adapter = None
                    else:
                        motion_stack = None
                    if not stopping.is_set():
                        async with recovery_lock:
                            await asyncio.to_thread(
                                recovery.failed,
                                module,
                                owner,
                                reason,
                                now=time.monotonic(),
                                cleanup_proven=cleanup,
                                permanent=permanent,
                            )
                if discovery_unproven:
                    return

        async def start_local() -> None:
            for name in ("motion_stack", "adapter"):
                group_tasks.append(asyncio.create_task(supervise_group(name)))

        camera_task = asyncio.create_task(camera.run())
        mapping_check = asyncio.create_task(supervise_mapping())
        snapshot_directory: tempfile.TemporaryDirectory[str] | None = None
        snapshot_task: asyncio.Task[None] | None = None
        snapshot_stop = asyncio.Event()
        try:
            if events is not None and sys.platform == "linux":
                environment[SNAPSHOT_PATH] = ""
                path = None
                try:
                    snapshot_directory = tempfile.TemporaryDirectory(
                        prefix=DIRECTORY_PREFIX, dir=SHM
                    )
                    snapshot_root = Path(snapshot_directory.name)
                    snapshot_root.chmod(0o700)
                    path = snapshot_root / SNAPSHOT_NAME
                    environment[SNAPSHOT_PATH] = str(path)
                except OSError as exc:
                    events.report("service", "process_snapshot_unavailable", str(exc))
                try:
                    collector = ProcessSnapshotCollector(
                        identity(os.getpid()), recovery.run_id, path
                    )
                except (OSError, ValueError, IndexError):
                    snapshots = ProcessSnapshotReader(recovery.run_id, None)
                else:
                    snapshots = collector
                    snapshot_task = asyncio.create_task(collector.run(snapshot_stop))
            await learning_service.start()
            await ports.prepare_socket(root / "service.sock")
            await server.start()
            ports.record(root / "service.sock")
            for number in signals:
                loop.add_signal_handler(number, stopping.set)
            # //Compatible: profile=None still propagates a single arbitrary child's exit.
            agent_env = events.agent_environment(environment) if events else environment
            if profile is not None:
                agent_env = await ports.video_environment(profile, agent_env)
            process = await asyncio.create_subprocess_exec(
                *command, env=agent_env, pass_fds=(events.reader,) if events else ()
            )
            if sys.platform == "linux":
                agent_proof = identity(process.pid)
            if events:
                events.close_reader()
            if process.returncode is not None:
                return await process.wait()
            watch(process, "agent")
            waiters[asyncio.create_task(stopping.wait())] = "stop"
            if profile is not None:
                startup = asyncio.create_task(start_local())
                waiters[startup] = "startup"
            while True:
                done, _ = await asyncio.wait(waiters, return_when=asyncio.FIRST_COMPLETED)
                if stopping.is_set():
                    return 0
                if process.returncode is not None:
                    return await process.wait()
                for task in done:
                    name = waiters.pop(task)
                    result = task.result()
                    if name == "agent":
                        return await process.wait()
                    if name == "startup":
                        continue
                    assert events is not None
                    events.report(name, "exited", returncode=result)
                    if name == "motion":
                        await ports.terminate_motion_stack(motion_stack)
                        motion_stack = None
                    elif name == "adapter":
                        await ports.terminate_motion_stack(adapter)
                        adapter = None
        finally:
            try:
                stopping.set()
                mapping_check.cancel()
                await asyncio.gather(mapping_check, return_exceptions=True)
                await asyncio.gather(*group_tasks, return_exceptions=True)
                if startup is not None and not startup.done():
                    startup.cancel()
                    await asyncio.gather(startup, return_exceptions=True)
                try:
                    await ports.terminate(process, 20)
                finally:
                    try:
                        await ports.terminate_motion_stack(adapter)
                    finally:
                        try:
                            await ports.terminate_motion_stack(motion_stack)
                        finally:
                            await camera.close()
                            await camera_task
                for task in waiters:
                    if not task.done():
                        task.cancel()
                await asyncio.gather(*waiters, return_exceptions=True)
                try:
                    if adapter_identity is not None:
                        path = root / "agent.sock"
                        if os.path.lexists(path) and ports.identity(path) == adapter_identity:
                            path.unlink()
                finally:
                    if events:
                        events.close()
                    await server.close()
                    await learning_service.close()
                    for number in signals:
                        loop.remove_signal_handler(number)
            finally:
                snapshot_stop.set()
                try:
                    if snapshot_task is not None:
                        await snapshot_task
                finally:
                    if snapshot_directory is not None:
                        snapshot_directory.cleanup()


async def stop(root: Path, *, ports: ServicePorts) -> int:
    private_directory(root)
    client = ServiceClient(ports.client(root / "service.sock", timeout_ms=3000))
    try:
        reply = await client.stop(ServiceStopRequest(v=1))
        if not reply.ok:
            return 1
    finally:
        await client.close()
    # Wait for the owner to reap its child and remove the endpoint before systemd restarts it.
    for _ in range(280):
        if not (root / "service.sock").exists():
            return 0
        await asyncio.sleep(0.1)
    return 1


def main(argv: list[str] | None = None, *, ports: ServicePorts) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("run", "stop"))
    parser.add_argument("--control-dir", type=Path, required=True)
    args = parser.parse_args(argv)
    preflight_complete = False
    try:
        if args.action == "stop":
            return asyncio.run(ports.stop(args.control_dir))
        profile = ports.runtime_profile(args.control_dir)
        if profile.kind != "real":
            raise ValueError("real vehicle profile required")
        env = dict(os.environ)
        expected = {
            "SENIOR_CREDENTIALS_FILE": "device.json",
            "SENIOR_DATABASE_PATH": "agent.db",
            "SENIOR_AGENT_SOCKET": "agent.sock",
        }
        for key, name in expected.items():
            if env.get(key) != str(args.control_dir / name):
                raise ValueError("Agent paths must use the selected directory")
        # Validate immutable configuration before opening service/ROS sockets.
        ports.adapter_command(
            profile, ports.read_credentials(args.control_dir / "device.json").robot_id
        )
        preflight_complete = True
        return asyncio.run(
            ports.supervise(
                args.control_dir,
                [sys.executable, "-m", "vehicle_manager.agent"],
                env,
                profile=profile,
            )
        )
    except (OSError, ValueError, ports.error) as exc:
        if isinstance(exc, ValueError) and type(exc) is ValueError:
            print(str(exc), file=sys.stderr)
        print(
            f"Vehicle service failed ({type(exc).__name__}). "
            "Check the private directory, configuration and service owner.",
            file=sys.stderr,
        )
        # systemd already declares RestartPreventExitStatus=78. Configuration
        # errors require an operator correction; retrying cannot repair them.
        return 78 if args.action == "run" and not preflight_complete else 1
