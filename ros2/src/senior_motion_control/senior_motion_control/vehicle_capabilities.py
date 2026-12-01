"""Production capability ports. Missing integrations cannot grant motion."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Generic, TypeVar

from vehicle_core.values import MapRef, OperationResult, Pose2D

if TYPE_CHECKING:
    from senior_localization.relocalization import PoseHint, Relocalizer
    from senior_mapping.archive import BundleManifest
    from senior_mapping.operations import MapOperations
    from senior_navigation.route import QualifiedRoute

T = TypeVar("T")


@dataclass(frozen=True)
class CapabilityResult(Generic[T]):
    module: str
    status: str
    reason: str
    value: T | None = None


class CapabilityPort:
    """An explicit absent adapter, never a synthetic production implementation."""

    def __init__(self, module: str) -> None:
        self.module = module

    def read(self) -> CapabilityResult[None]:
        return CapabilityResult(self.module, "unavailable", "adapter_not_connected")


class VehicleCapabilities:
    def __init__(
        self,
        *,
        map_operations: MapOperations | None = None,
        relocalizer: Relocalizer | None = None,
        route: QualifiedRoute | None = None,
    ) -> None:
        self.mapping = (
            CapabilityPort("mapping")
            if map_operations is None
            else MapManagementAdapter(map_operations)
        )
        self.localization = (
            CapabilityPort("localization")
            if relocalizer is None
            else LocalizationAdapter(relocalizer)
        )
        self.navigation = (
            CapabilityPort("navigation")
            if route is None
            else NavigationAdapter(route, self.localization)
        )
        self.gps = CapabilityPort("gps")

    def navigate(self, goal: Pose2D) -> CapabilityResult[None]:
        # No command sink is held here: unavailable localization cannot issue motion.
        return CapabilityResult("navigation", "unavailable", "map_pose_not_confirmed")


class MapManagementAdapter:
    """Expose existing persisted map operations without a second state store."""

    def __init__(self, operations: MapOperations) -> None:
        self.operations = operations

    async def query(self, operation_id: str) -> OperationResult:
        return await self.operations.query(operation_id)

    async def export_bundle(
        self, map_ref: MapRef, destination: Path, *, operation_id: str | None = None
    ) -> BundleManifest:
        return await self.operations.export_bundle(map_ref, destination, operation_id=operation_id)

    async def import_bundle(
        self, path: Path, robot_id: str, *, operation_id: str | None = None
    ) -> OperationResult:
        return await self.operations.import_bundle(path, robot_id, operation_id=operation_id)


class LocalizationAdapter:
    """A Home/initial hint never substitutes for the existing scan match."""

    def __init__(self, relocalizer: Relocalizer) -> None:
        self.relocalizer = relocalizer

    async def begin(self, map_ref: MapRef, hint: PoseHint | None = None) -> OperationResult:
        return await self.relocalizer.begin(map_ref, hint)

    def read(self) -> CapabilityResult[Pose2D]:
        if not self.relocalizer.ready:
            return CapabilityResult("localization", "unavailable", self.relocalizer.reason)
        return CapabilityResult("localization", "available", "scan_match", self.relocalizer.pose)


class NavigationAdapter:
    """Reuse QualifiedRoute admission; never derive a route from an unconfirmed pose."""

    def __init__(
        self, route: QualifiedRoute, localization: CapabilityPort | LocalizationAdapter
    ) -> None:
        self.route = route
        self.localization = localization

    async def run(
        self, map_ref: MapRef, generation: str, poses: Sequence[Pose2D]
    ) -> CapabilityResult[bool]:
        if self.localization.read().status != "available":
            return CapabilityResult("navigation", "unavailable", "map_pose_not_confirmed")
        accepted = await self.route.run(map_ref, generation, poses)
        return CapabilityResult("navigation", "available", "route_completed", accepted)
