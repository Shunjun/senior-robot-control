"""Replay existing N10Plus fixture bytes through the standalone C++ timing test."""

import subprocess
import sys
import tempfile
from pathlib import Path

from n10plus_fixture import packet

with tempfile.TemporaryDirectory(prefix="lidar-beam-") as directory:
    path = Path(directory) / "packets.bin"
    starts = [35000, *range(500, 35000, 1500), 35000, 500]
    path.write_bytes(
        b"".join(
            packet(start, (start + 1500) % 36000, echo_mm=100) for start in starts if start != 9500
        )
    )
    subprocess.run([sys.argv[1], str(path)], check=True)
