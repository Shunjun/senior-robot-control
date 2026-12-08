"""Manual drive state, local speed configuration and final velocity output."""

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import Literal

from minimal_vehicle.distance_limit import limit_linear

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


class Drive:
    """Own the held command, last scan distances and process-local software estop."""

    def __init__(self, config: DriveConfig, publish: Callable[[Velocity], None]) -> None:
        self.config = config
        self.publish = publish
        self.front_m: float | None = None
        self.rear_m: float | None = None
        self._held_input: tuple[float, float, Gear] | None = None
        self.velocity = Velocity()
        self.estop_latched = False
        self.estop_revision = 0

    def set_input(self, linear: float, turn: float, gear: Gear) -> None:
        """Convert a normalized input into the requested velocity."""
        if self.estop_latched:
            return
        self._held_input = (linear, turn, gear)
        self.refresh()

    def update_config(self, config: DriveConfig) -> None:
        """Apply a saved configuration to the currently held normalized input."""
        self.config = config
        self.refresh()

    def _requested_velocity(self) -> Velocity:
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
        self.front_m = front_m
        self.rear_m = rear_m
        self.refresh()

    def stop(self) -> None:
        """Discard the held input and publish zero immediately."""
        self._held_input = None
        self.refresh()

    def estop(self) -> None:
        """Latch an explicit software estop and discard the held command."""
        if not self.estop_latched:
            self.estop_latched = True
            self.estop_revision += 1
        self.stop()

    def reset_estop(self, revision: int) -> bool:
        """Clear the latch for the current revision and continue publishing zero."""
        if revision != self.estop_revision:
            return False
        if self.estop_latched:
            self.estop_latched = False
            self.estop_revision += 1
        self.stop()
        return True

    def refresh(self) -> None:
        """Publish the held velocity using the current directional limit."""
        requested = self._requested_velocity()
        limited_linear = limit_linear(
            requested.linear,
            self.config.high_linear_mps,
            self.front_m,
            self.rear_m,
        )
        self.velocity = Velocity(limited_linear, requested.turn)
        self.publish(self.velocity)
