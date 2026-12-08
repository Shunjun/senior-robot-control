"""Installed fixed actions bound to the original production platform owners.

//Compatible: existing SDK provides the actual CLI/runtime bindings during the
migration; this is not an independently deployed manager factory.
"""

import sys

from vehicle_manager.operator_actions import docker_action
from vehicle_manager.operator_actions import main as execute
from vehicle_manager.operator_cli import _ports


def main() -> int:
    if sys.argv[1:] == ["docker-request"]:
        return docker_action(ports=_ports())
    return execute(sys.argv[1:], ports=_ports())


if __name__ == "__main__":
    raise SystemExit(main())
