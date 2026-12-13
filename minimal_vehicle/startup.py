"""Data gates for one supervised startup; no ROS imports or sleeps."""

import asyncio
import math

INPUTS = frozenset({"wheel", "imu", "installation", "raw", "fused_odom", "fused_tf", "compensated"})


class Startup:
    def __init__(self, run_id: str, started_at: float):
        self.run_id = run_id
        self.started_at = started_at
        self.inputs: set[str] = set()
        self.rejected: dict[str, str] = {}
        self.fusion = asyncio.Event()

    def observe(self, name: str, stamp: float, *, valid: bool = True) -> bool:
        if valid and math.isfinite(stamp) and stamp >= self.started_at:
            self.inputs.add(name)
            self.rejected.pop(name, None)
        elif name not in self.inputs:
            self.rejected[name] = "invalid_data" if not valid else "before_current_run"
        if {"fused_odom", "fused_tf", "compensated"} <= self.inputs:
            self.fusion.set()
        return name in self.inputs

    def snapshot(self) -> dict:
        return {
            "run_id": self.run_id,
            "inputs": sorted(self.inputs),
            "missing": sorted(INPUTS - self.inputs),
            "rejected": dict(self.rejected),
        }

    @property
    def chassis_ready(self) -> bool:
        return {"wheel", "imu", "installation"} <= self.inputs

    @property
    def raw_ready(self) -> bool:
        return self.chassis_ready and "raw" in self.inputs
