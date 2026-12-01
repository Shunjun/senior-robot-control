"""Read-only physical geometry consumed by perception algorithms."""

from typing import Protocol


class PerceptionGeometry(Protocol):
    @property
    def length(self) -> float: ...

    @property
    def width(self) -> float: ...

    @property
    def sensor_error(self) -> float: ...
