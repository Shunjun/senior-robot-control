from senior_contracts.mapping import MapCreateBody
from senior_perception.scan_access import SensorAccessPorts
from senior_perception.scan_gap_compensation import ScanGapCompensator


class MissingSensorError:
    length: float = 0.55
    width: float = 0.55


body = MapCreateBody(nmae="Map", expected_generation=0)  # expect: call-arg
ScanGapCompensator(MissingSensorError())  # expect: arg-type


def wrong_body_frame() -> int:
    return 42


def dimensions() -> tuple[float, float]:
    return 0.55, 0.55


SensorAccessPorts(wrong_body_frame, dimensions)  # expect: arg-type
