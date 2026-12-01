"""Undecoded scan receipt shared by ingress and motion control."""

from __future__ import annotations

from array import array
from collections.abc import MutableSequence, Sequence
from dataclasses import dataclass
from typing import TypeGuard, overload

from senior_perception.vision.raw_capture import RawCaptureHeader


def _float_array(value: object) -> TypeGuard[array[float]]:
    # Python's f/d array typecodes guarantee float elements without walking rays.
    return isinstance(value, array) and value.typecode in {"f", "d"}


def _number(value: object) -> float:
    if not isinstance(value, (float, int)):
        raise TypeError("scan SDK field is not numeric")
    return float(value)  # NaN and both infinities retain their original meaning.


class _BorrowedRanges(Sequence[float]):
    """Lazy compatibility view; neither construction nor access copies the ray buffer."""

    def __init__(self, values: Sequence[object]) -> None:
        self.values = values

    def __len__(self) -> int:
        return len(self.values)

    @overload
    def __getitem__(self, index: int) -> float: ...

    @overload
    def __getitem__(self, index: slice) -> Sequence[float]: ...

    def __getitem__(self, index: int | slice) -> float | Sequence[float]:
        if isinstance(index, slice):
            return _BorrowedRanges(self.values[index])
        return _number(self.values[index])

    def __setitem__(self, index: int, value: float) -> None:
        # //Compatible: old local callers may mutate their original list fixture.
        if not isinstance(self.values, MutableSequence):
            raise TypeError("original scan ranges are not mutable")
        self.values[index] = value


class SafetyScanView:
    """Typed access at the real SDK edge; executor construction never decodes rays."""

    def __init__(self, sdk_message: object) -> None:
        self.sdk_message = sdk_message
        self._ranges: Sequence[float] | None = None

    def field(self, name: str) -> object:
        return getattr(self.sdk_message, name)

    def _text(self, name: str) -> str:
        value = self.field(name)
        if not isinstance(value, str):
            raise TypeError("scan SDK field is not text")
        return value

    @property
    def ranges(self) -> Sequence[float]:
        if self._ranges is None:
            value = self.field("ranges")
            if _float_array(value):
                self._ranges = value  # Borrow the same native f/d buffer, with no scan/copy.
            elif isinstance(value, Sequence):
                self._ranges = _BorrowedRanges(value)
            else:
                raise TypeError("scan SDK ranges are not a sequence")
        return self._ranges

    @property
    def raw_capture(self) -> object:
        return self.field("raw_capture")

    @property
    def frame_id(self) -> str:
        return self._text("frame_id")

    @property
    def source_epoch(self) -> str:
        return self._text("source_epoch")

    @property
    def raw_source(self) -> str:
        return self._text("raw_source")

    @property
    def sequence(self) -> int:
        value = self.field("sequence")
        if not isinstance(value, int):
            raise TypeError("scan SDK sequence is not an integer")
        return value

    @property
    def angle_min(self) -> float:
        return _number(self.field("angle_min"))

    @property
    def angle_increment(self) -> float:
        return _number(self.field("angle_increment"))

    @property
    def range_min(self) -> float:
        return _number(self.field("range_min"))

    @property
    def range_max(self) -> float:
        return _number(self.field("range_max"))

    @property
    def sensor_x(self) -> float:
        return _number(self.field("sensor_x"))

    @property
    def sensor_y(self) -> float:
        return _number(self.field("sensor_y"))

    @property
    def sensor_yaw(self) -> float:
        return _number(self.field("sensor_yaw"))

    @property
    def transform_stamp(self) -> float:
        return _number(self.field("transform_stamp"))


@dataclass(frozen=True)
class PredictedReturn:
    """Current avoidance-only range and its unrenewed real acquisition seed."""

    index: int
    distance: float
    missing_frames: int
    seed_capture: RawCaptureHeader


@dataclass(frozen=True, init=False)
class RawSafetyObservation:
    """Bounded ingress message retained without decoding its rays in the ROS executor."""

    message: SafetyScanView
    received: float
    received_ros: float
    stamp: float
    measurement_steady: float
    predictions: tuple[PredictedReturn, ...] = ()

    def __init__(
        self,
        message: object,
        received: float,
        received_ros: float,
        stamp: float,
        measurement_steady: float,
        predictions: tuple[PredictedReturn, ...] = (),
    ) -> None:
        view = message if isinstance(message, SafetyScanView) else SafetyScanView(message)
        # Explicit frozen dataclass initialization keeps the existing immutable receipt.
        object.__setattr__(self, "message", view)
        object.__setattr__(self, "received", received)
        object.__setattr__(self, "received_ros", received_ros)
        object.__setattr__(self, "stamp", stamp)
        object.__setattr__(self, "measurement_steady", measurement_steady)
        object.__setattr__(self, "predictions", predictions)
