"""Manual and navigation drive state, local speed configuration and final velocity output."""

import math
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Literal

from minimal_vehicle.distance_limit import limit_linear
from vehicle_core.sensor_policy import default_policy

Gear = Literal["low", "high"]


@dataclass(frozen=True)
class DriveConfig:
    """Configured linear and angular limits in m/s and rad/s."""

    low_linear_mps: float
    high_linear_mps: float
    low_angular_rps: float
    high_angular_rps: float
    reverse_linear_mps: float

    def __post_init__(self) -> None:
        limits = (
            self.low_linear_mps,
            self.high_linear_mps,
            self.low_angular_rps,
            self.high_angular_rps,
            self.reverse_linear_mps,
        )
        if any(not math.isfinite(value) or value < 0 for value in limits):
            raise ValueError("speed limits must be finite and nonnegative")
        if self.low_linear_mps > self.high_linear_mps:
            raise ValueError("low linear speed must not exceed high linear speed")


@dataclass(frozen=True)
class Velocity:
    """Linear x and angular z in the vehicle frame."""

    linear: float = 0.0
    turn: float = 0.0


COMMAND_TIMEOUT_SECONDS = 0.25


@dataclass(frozen=True)
class ChassisLink:
    """Serial readiness and identity of the driver's current connection."""

    generation: str
    connected: bool


class NavigationRun:
    """One revocable output grant. Never reuse it for a resumed goal."""

    def __init__(self, drive: "Drive") -> None:
        self._drive = drive
        self.projected = False
        self.ranges = (None, None)
        self.latest_ranges = self.ranges
        self.scan_deadline = 0.0
        self.permit_deadline = 0.0
        self.velocity = Velocity()

    @property
    def active(self) -> bool:
        return self._drive.navigation is self

    def receive(self, linear_mps: float, angular_rps: float) -> None:
        if not self.active:
            return
        if math.isfinite(linear_mps) and math.isfinite(angular_rps):
            self.ranges = self.latest_ranges
            self.velocity = Velocity(linear_mps, angular_rps)
            self._drive._new_command()
        else:
            self.velocity = Velocity()
            self._drive.refresh()

    def observe_projection(self, front, rear, remaining):
        if self.active:
            self.latest_ranges = (front, rear)
            # A later projection may tighten the held command. Relax only
            # when a new controller decision checked the corresponding scan.
            self.ranges = tuple(
                min((v for v in pair if v is not None), default=None)
                for pair in zip(self.ranges, self.latest_ranges, strict=True)
            )
            self.scan_deadline = time.monotonic() + remaining
            self._drive.refresh()

    def revoke(self) -> None:
        if self.active:
            self._drive.revoke_navigation()


class Drive:
    """Own the held command, last scan distances and process-local software estop."""

    def __init__(
        self,
        config: DriveConfig,
        publish: Callable[[Velocity], None],
        *,
        chassis_required: bool = False,
    ) -> None:
        self.config = config
        self.publish = publish
        self.front_m: float | None = None
        self.rear_m: float | None = None
        self._held_input: tuple[float, float, Gear] | None = None
        self.velocity = Velocity()
        self.estop_latched = False
        self.estop_revision = 0
        self.navigation: NavigationRun | None = None
        self._scan_deadline = 0.0
        self._command_deadline = 0.0
        self.chassis_link = ChassisLink("", False) if chassis_required else None

    @property
    def chassis_available(self) -> bool:
        return self.chassis_link is None or self.chassis_link.connected

    def update_chassis_link(self, link: ChassisLink) -> bool:
        """Discard output on an edge, including a missed disconnect between generations."""
        if link == self.chassis_link:
            return False
        self.chassis_link = link
        self._held_input = None
        self._command_deadline = 0.0
        self.navigation = None
        self.refresh()
        return True

    def _new_command(self) -> None:
        """Only a new sample from the selected source extends its lifetime."""
        self._command_deadline = time.monotonic() + COMMAND_TIMEOUT_SECONDS
        self.refresh()

    @property
    def command_expired(self) -> bool:
        """Wake the output loop at expiry even between periodic publications."""
        deadline = self._command_deadline
        run = self.navigation
        if run is not None and run.projected:
            deadline = min(deadline, self._scan_deadline, run.scan_deadline, run.permit_deadline)
        return time.monotonic() >= deadline

    def start_navigation(self) -> NavigationRun:
        """Grant output after the task owner has checked manual authority."""
        if (
            self.estop_latched
            or not self.chassis_available
            or self._held_input is not None
            or self.navigation is not None
        ):
            raise RuntimeError("drive unavailable for navigation")
        self.navigation = NavigationRun(self)
        return self.navigation

    def revoke_navigation(self) -> None:
        """Revoke before manual acquisition, map replacement or shutdown."""
        if self.navigation is not None:
            self.navigation = None
            self.refresh()

    def set_input(self, linear: float, turn: float, gear: Gear) -> None:
        """Convert a normalized input into the requested velocity."""
        if self.estop_latched or not self.chassis_available:
            return
        self.revoke_navigation()
        if not math.isfinite(linear) or not math.isfinite(turn):
            self.stop()
            return
        self._held_input = (linear, turn, gear)
        self._new_command()

    def update_config(self, config: DriveConfig) -> None:
        """Apply a saved configuration to the currently held normalized input."""
        self.config = config
        self.refresh()

    def _requested_velocity(self) -> Velocity:
        if self.estop_latched or not self.chassis_available or self.command_expired:
            return Velocity()
        run = self.navigation
        if run is not None:
            if time.monotonic() >= self._scan_deadline:
                return Velocity()
            linear = run.velocity.linear
            distance = self.rear_m if linear < 0 else self.front_m
            if distance is None or not math.isfinite(distance) or distance < 0:
                return Velocity()
            if run.projected:
                # The native check covers this exact arc. Scale both components
                # together so speed limits cannot steer it into an unchecked turn.
                v, w = linear, run.velocity.turn
                cap = self.config.reverse_linear_mps if v < 0 else self.config.high_linear_mps
                scale = min(1.0, cap / abs(v)) if v else 1.0
                if w:
                    scale = min(scale, self.config.high_angular_rps / abs(w))
                if v:
                    limited = limit_linear(v, self.config.high_linear_mps, *run.ranges)
                    scale = min(scale, abs(limited / v))
                return Velocity(v * scale, w * scale)
            turn_limit = self.config.high_angular_rps
            return Velocity(
                max(linear, -self.config.reverse_linear_mps),
                max(-turn_limit, min(run.velocity.turn, turn_limit)),
            )
        if self._held_input is None:
            return Velocity()
        linear, turn, gear = self._held_input
        if gear == "low":
            max_linear = self.config.low_linear_mps
            max_turn = self.config.low_angular_rps
        else:
            max_linear = self.config.high_linear_mps
            max_turn = self.config.high_angular_rps
        # Limit the converted reverse request, including partial stick deflection.
        requested_linear = max(linear * max_linear, -self.config.reverse_linear_mps)
        return Velocity(requested_linear, turn * max_turn)

    def observe(self, front_m: float | None, rear_m: float | None) -> None:
        """Replace both directional observations from one scan and apply the limit."""
        # LaserScan reaches this adapter without a mapped monotonic capture
        # time. Bound silence from receipt using the shared sensor policy.
        self._scan_deadline = time.monotonic() + default_policy().hard_age_s
        self.front_m = front_m
        self.rear_m = rear_m
        self.refresh()

    def stop(self) -> None:
        """Release manual input. Web disconnects must leave autonomous runs alone."""
        self._held_input = None
        if self.navigation is None:
            self.refresh()

    def estop(self) -> None:
        """Latch an explicit software estop and discard the held command."""
        if not self.estop_latched:
            self.estop_latched = True
            self.estop_revision += 1
        self.navigation = None
        self.stop()

    def reset_estop(self, revision: int) -> bool:
        """Clear the latch for the current revision and continue publishing zero."""
        if revision != self.estop_revision:
            return False
        if self.estop_latched:
            self.estop_latched = False
            self.estop_revision += 1
        self.navigation = None
        self.stop()
        return True

    def refresh(self) -> None:
        """Publish the held velocity using the current directional limit."""
        requested = self._requested_velocity()
        if self.navigation is not None and self.navigation.projected:
            self.velocity = requested
            self.publish(requested)
            return
        limited_linear = limit_linear(
            requested.linear,
            self.config.high_linear_mps,
            self.front_m,
            self.rear_m,
        )
        self.velocity = Velocity(limited_linear, requested.turn)
        self.publish(self.velocity)
