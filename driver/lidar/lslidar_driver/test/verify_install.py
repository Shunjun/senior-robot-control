"""Verify real Humble package/type support provenance; does not start a ROS node."""

import argparse
import json
import subprocess
from pathlib import Path


def main():
    from ament_index_python.packages import get_package_prefix
    from rclpy.type_support import check_for_type_support
    from rosidl_runtime_py.utilities import get_message, get_service

    arguments = argparse.ArgumentParser(description=__doc__)
    arguments.add_argument("--install-root", type=Path, required=True)
    arguments.add_argument("--vendor-msgs", type=Path)
    args = arguments.parse_args()
    expected_root = args.install_root.resolve()
    prefixes = {
        package: Path(get_package_prefix(package)).resolve()
        for package in ("lslidar_driver", "lslidar_msgs")
    }
    for prefix in prefixes.values():
        assert prefix == expected_root or expected_root in prefix.parents, prefixes

    source = Path(__file__).resolve().parents[2] / "lslidar_msgs"
    definitions = sorted(source.glob("msg/*.msg")) + sorted(source.glob("srv/*.srv"))
    assert len(list(source.glob("msg/*.msg"))) == 2
    assert len(list(source.glob("srv/*.srv"))) == 11
    for definition in definitions:
        kind = definition.parent.name
        cls = (get_message if kind == "msg" else get_service)(
            f"lslidar_msgs/{kind}/{definition.stem}"
        )
        check_for_type_support(cls)
        installed = prefixes["lslidar_msgs"] / "share/lslidar_msgs" / kind / definition.name
        assert installed.read_bytes() == definition.read_bytes(), str(installed)
    packet = get_message("lslidar_msgs/msg/LslidarPacket")()
    assert len(packet.data) == 1212

    if args.vendor_msgs:
        files = sorted(path for path in args.vendor_msgs.rglob("*") if path.is_file())
        assert len(files) == 15
        for original in files:
            copied = source / original.relative_to(args.vendor_msgs)
            assert copied.read_bytes() == original.read_bytes(), str(copied)

    executable = prefixes["lslidar_driver"] / "lib/lslidar_driver/lslidar_driver_node"
    linked = subprocess.check_output(["ldd", str(executable)], text=True)
    assert "libpcl" not in linked and "libpcap" not in linked, linked
    print(
        json.dumps(
            {
                "prefixes": {name: str(path) for name, path in prefixes.items()},
                "interfaces_with_typesupport": len(definitions),
                "vendor_files_byte_identical": 15 if args.vendor_msgs else None,
                "packet_data_length": len(packet.data),
            },
            indent=2,
        )
    )
    print(linked)


if __name__ == "__main__":
    main()
