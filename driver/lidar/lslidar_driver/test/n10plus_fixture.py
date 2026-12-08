"""Linux PTY bytes for the physical N10Plus UART protocol, not ROS message fakes."""

import os
import struct


def packet(start, end, distance_mm=4000, echo_mm=2000, landmark=False):
    data = bytearray(108)
    data[:2] = b"\xa5\x5a"
    struct.pack_into(">H", data, 5, start)
    for group in range(16):
        near_distance = 1000 if landmark and start == 9000 else echo_mm
        near_intensity = 99 if landmark and start == 9000 else 42
        struct.pack_into(
            ">HBHB", data, 7 + 6 * group, distance_mm, 11, near_distance, near_intensity
        )
    struct.pack_into(">H", data, 105, end)
    data[-1] = sum(data[:-1]) & 255
    return bytes(data)


def write_all(master, data):
    while data:
        written = os.write(master, data)
        data = data[written:]


def replace_alias(alias, target):
    pending = alias.with_suffix(".next")
    pending.symlink_to(target)
    os.replace(pending, alias)
