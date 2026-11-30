"""Native graph/raster transfer DTOs and the actual ROS SDK projection boundary.

These model the existing private JSON cut, not parallel ROS .msg/.srv definitions.
"""

import math
from collections.abc import Iterable
from typing import Literal, TypedDict, overload

from pydantic import Field, TypeAdapter
from senior_contracts.base import OpenBody
from senior_perception.vision.raw_capture import RawCaptureHeader, capture_from_message

from senior_mapping.evidence import SourceIdentity

_SDK_TEXT = TypeAdapter(str)
_SDK_BOOL = TypeAdapter(bool)
_SDK_INT = TypeAdapter(int)
_SDK_FLOAT = TypeAdapter(float)


class SourceWire(TypedDict):
    backend_boot: str
    bridge_boot_id: str
    source_epoch: str
    capture_generation: int
    clock_generation: int
    raw_gid: str
    bridge_gid: str


def source_wire(source: SourceIdentity) -> SourceWire:
    return SourceWire(
        backend_boot=source.backend_boot,
        bridge_boot_id=source.bridge_boot_id,
        source_epoch=source.source_epoch,
        capture_generation=source.capture_generation,
        clock_generation=source.clock_generation,
        raw_gid=source.raw_gid,
        bridge_gid=source.bridge_gid,
    )


class GraphAnchor(OpenBody):
    # //Compatible: old direct native reference adapters used text vertex IDs.
    id: int | str
    x: float
    y: float
    yaw: float

    @overload
    def __getitem__(self, key: Literal["id"]) -> int | str: ...
    @overload
    def __getitem__(self, key: Literal["x", "y", "yaw"]) -> float: ...
    def __getitem__(self, key: Literal["id", "x", "y", "yaw"]) -> int | str | float:
        # //Compatible: precise old direct-reader subscription, never an untyped dictionary.
        if key == "id":
            return self.id
        if key == "x":
            return self.x
        if key == "y":
            return self.y
        return self.yaw


class GraphCut(OpenBody):
    boot_id: str
    sequence: int
    odom_frame: str
    map_frame: str
    anchors: list[GraphAnchor]


class GraphCapture(GraphCut):
    prefix: str
    pair_digest: str


class ReferenceGraph(OpenBody):
    boot_id: str
    sequence: int
    anchors: list[GraphAnchor]
    keyframe_id: int | str
    odom: list[float] = Field(min_length=3, max_length=3)
    capture: RawCaptureHeader | None = None

    @overload
    def __getitem__(self, key: Literal["anchors"]) -> list[GraphAnchor]: ...
    @overload
    def __getitem__(self, key: Literal["sequence"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["keyframe_id"]) -> int | str: ...
    def __getitem__(
        self, key: Literal["anchors", "sequence", "keyframe_id"]
    ) -> list[GraphAnchor] | int | str:
        # //Compatible: existing external native-reference readers use these three fixed keys.
        if key == "anchors":
            return self.anchors
        if key == "sequence":
            return self.sequence
        return self.keyframe_id


class GraphObservation(GraphCut, ReferenceGraph):
    keyframe_id: int
    capture: RawCaptureHeader
    stamp: float
    sensor: list[float] = Field(min_length=3, max_length=3)
    angle_min: float
    angle_increment: float
    odom: list[float] = Field(min_length=3, max_length=3)
    range_min: float
    range_max: float
    ranges: list[float | None]


class RasterCut(OpenBody):
    boot_id: str
    sequence: int
    grid_id: str
    width: int
    height: int
    resolution: float
    origin: list[float] = Field(min_length=3, max_length=3)
    cells_b64: str


def sdk_text(value: object, name: str) -> str:
    return _SDK_TEXT.validate_python(getattr(value, name), strict=True)


def sdk_field(value: object, name: str) -> object:
    return getattr(value, name)


def sdk_bool(value: object, name: str) -> bool:
    return _SDK_BOOL.validate_python(sdk_field(value, name), strict=True)


def sdk_method(value: object, name: str, *args: object) -> object:
    method = sdk_field(value, name)
    if not callable(method):
        raise TypeError("SDK method is not callable")
    return method(*args)


def sdk_int(value: object, name: str) -> int:
    return _SDK_INT.validate_python(getattr(value, name), strict=True)


def sdk_float(value: object, name: str) -> float:
    return _SDK_FLOAT.validate_python(getattr(value, name), strict=True)


def graph_from_sdk(response: object) -> GraphCut:
    frames = sdk_field(response, "keyframes")
    if not isinstance(frames, Iterable):
        raise ValueError("invalid graph keyframes")
    return GraphCut(
        boot_id=sdk_text(response, "boot_id"),
        sequence=sdk_int(response, "graph_commit_sequence"),
        odom_frame=sdk_text(response, "odom_frame"),
        map_frame=sdk_text(response, "map_frame"),
        anchors=[
            GraphAnchor(
                id=sdk_int(frame, "id"),
                x=sdk_float(frame, "x"),
                y=sdk_float(frame, "y"),
                yaw=sdk_float(frame, "yaw"),
            )
            for frame in frames
        ],
    )


def observation_from_sdk(response: object) -> GraphObservation:
    graph = graph_from_sdk(response)
    scan = sdk_field(response, "scan")
    sign = sdk_int(response, "raw_ray_angle_sign")
    if sign not in (-1, 1):
        raise ValueError("SLAM scan geometry is unavailable")
    ranges = sdk_field(scan, "ranges")
    if not isinstance(ranges, Iterable):
        raise ValueError("invalid scan ranges")
    values = [_SDK_FLOAT.validate_python(value, strict=True) for value in ranges]
    stamp = sdk_field(response, "sample_stamp")
    return GraphObservation(
        boot_id=graph.boot_id,
        sequence=graph.sequence,
        odom_frame=graph.odom_frame,
        map_frame=graph.map_frame,
        anchors=graph.anchors,
        keyframe_id=sdk_int(response, "committed_keyframe_id"),
        capture=capture_from_message(sdk_field(scan, "capture")),
        stamp=sdk_int(stamp, "sec") + sdk_int(stamp, "nanosec") * 1e-9,
        sensor=[
            sdk_float(response, "corrected_sensor_x"),
            sdk_float(response, "corrected_sensor_y"),
            sdk_float(response, "corrected_sensor_yaw"),
        ],
        angle_min=sdk_float(scan, "angle_min") * sign,
        angle_increment=sdk_float(scan, "angle_increment") * sign,
        odom=[
            sdk_float(response, "original_odom_x"),
            sdk_float(response, "original_odom_y"),
            sdk_float(response, "original_odom_yaw"),
        ],
        range_min=sdk_float(scan, "range_min"),
        range_max=sdk_float(scan, "range_max"),
        ranges=[value if math.isfinite(value) else None for value in values],
    )
