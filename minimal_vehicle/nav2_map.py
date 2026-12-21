"""ROS outputs scoped to one selected five-state SLAM session."""

from __future__ import annotations

from array import array
from math import cos, sin
from typing import TYPE_CHECKING

from senior_contracts.snapshot import RobotPosePayload

from minimal_vehicle.raster import CellDisplay, navigation_cells

if TYPE_CHECKING:
    from builtin_interfaces.msg import Time

    from minimal_vehicle.slam_io import SlamIO

MAP_TOPIC = "/minimal_vehicle/nav2/map"
# U, M, I, C, S in native byte order. int8 reads 0xff as -1.
_OCCUPANCY = bytes.maketrans(bytes(range(5)), bytes([255, 0, 0, 100, 100]))


def occupancy(display: CellDisplay) -> array:
    return array("b", navigation_cells(display).translate(_OCCUPANCY))


class NavigationMap:
    def __init__(self, io: SlamIO) -> None:
        self._io = io
        self._grid = io.node.create_publisher(io.grid_type, MAP_TOPIC, io.grid_qos)
        self._tf = io.node.create_publisher(io.tf_message_type, "/tf", 100)
        self._last_stamp = 0
        self._revision = (0, 0)
        self._anchor: RobotPosePayload | None = None
        self._published_ns = 0
        self._initial_odom: Time | None = None

    def publish_cells(self, display: CellDisplay) -> None:
        if self._grid is None:
            return
        grid = self._io.grid_type()
        grid.header.frame_id = self._io.config.map_frame
        grid.header.stamp = self._io.node.get_clock().now().to_msg()
        geometry = display.geometry
        grid.info.width = geometry.width
        grid.info.height = geometry.height
        grid.info.resolution = geometry.resolution
        origin = grid.info.origin
        origin.position.x = geometry.x
        origin.position.y = geometry.y
        origin.orientation.z = sin(geometry.yaw / 2)
        origin.orientation.w = cos(geometry.yaw / 2)
        grid.data = occupancy(display)
        self._grid.publish(grid)

    def publish_anchor(
        self, stamp: Time, anchor: RobotPosePayload, revision: tuple[int, int] = (0, 0)
    ) -> None:
        # Called on the asyncio loop, including callbacks queued before deselection.
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if (
            self._tf is None
            or ns <= 0
            or ns < self._last_stamp
            or revision < self._revision
            or (ns == self._last_stamp and revision == self._revision)
        ):
            return
        # Order corrections by their observation time, independently of the
        # newer EKF samples already available to the controller.
        self._last_stamp = ns
        self._revision = revision
        self._anchor = anchor
        if ns >= self._published_ns:
            self._publish_transform(stamp, ns, anchor)
        if self._initial_odom is not None:
            self.publish_odometry(self._initial_odom)
            self._initial_odom = None

    def publish_odometry(self, stamp: Time) -> None:
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self._tf is None or ns <= self._published_ns:
            return
        if self._anchor is None:
            previous = self._initial_odom
            if previous is None or ns > previous.sec * 1_000_000_000 + previous.nanosec:
                self._initial_odom = stamp
            return
        self._publish_transform(stamp, ns, self._anchor)

    def _publish_transform(self, stamp: Time, ns: int, anchor: RobotPosePayload) -> None:
        transform = self._io._transform_type()
        transform.header.frame_id = self._io.config.map_frame
        transform.header.stamp = stamp
        transform.child_frame_id = self._io.config.odom_frame
        transform.transform.translation.x = anchor.x
        transform.transform.translation.y = anchor.y
        transform.transform.rotation.z = sin(anchor.yaw / 2)
        transform.transform.rotation.w = cos(anchor.yaw / 2)
        self._tf.publish(self._io.tf_message_type(transforms=[transform]))
        self._published_ns = ns

    def close(self) -> None:
        self._io.node.destroy_publisher(self._grid)
        self._io.node.destroy_publisher(self._tf)
        self._grid = self._tf = None
