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

    # 拒绝非有限值、负限速和高低档线速度上限倒置。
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

    # 绑定速度发布接口，初始无输入、无测距且急停未锁定。
    def __init__(self, config: DriveConfig, publish: Callable[[Velocity], None]) -> None:
        self.config = config
        self.publish = publish
        self.front_m: float | None = None
        self.rear_m: float | None = None
        self._held_input: tuple[float, float, Gear] | None = None
        self.velocity = Velocity()
        self.estop_latched = False
        self.estop_revision = 0

    # 急停时忽略输入，否则保存归一化指令并立即重算输出。
    def set_input(self, linear: float, turn: float, gear: Gear) -> None:
        """Convert a normalized input into the requested velocity."""
        if self.estop_latched:
            return
        self._held_input = (linear, turn, gear)
        self.refresh()

    # 替换限速参数并将其应用到仍按住的指令。
    def update_config(self, config: DriveConfig) -> None:
        """Apply a saved configuration to the currently held normalized input."""
        self.config = config
        self.refresh()

    # 按档位缩放线速度和转速，再单独限制倒车速度，无输入时返回零速。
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

    # 同时更新一帧扫描的前后距离并重新限速。
    def observe(self, front_m: float | None, rear_m: float | None) -> None:
        """Replace both directional observations from one scan and apply the limit."""
        self.front_m = front_m
        self.rear_m = rear_m
        self.refresh()

    # 丢弃持续输入并立即发布零速。
    def stop(self) -> None:
        """Discard the held input and publish zero immediately."""
        self._held_input = None
        self.refresh()

    # 首次锁定时递增版本，每次急停都清空指令并停车。
    def estop(self) -> None:
        """Latch an explicit software estop and discard the held command."""
        if not self.estop_latched:
            self.estop_latched = True
            self.estop_revision += 1
        self.stop()

    # 只接受当前版本的复位，解锁后更新版本并保持停车。
    def reset_estop(self, revision: int) -> bool:
        """Clear the latch for the current revision and continue publishing zero."""
        if revision != self.estop_revision:
            return False
        if self.estop_latched:
            self.estop_latched = False
            self.estop_revision += 1
        self.stop()
        return True

    # 根据行驶方向限制线速度，保留请求转速并发布最终速度。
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
