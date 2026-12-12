"""Five-tier linear speed limit for the direction of travel."""

from math import copysign


# 按行驶方向选取距离并预留十厘米，从高档向下寻找可用限速，缺测时只限制最高速度。
def limit_linear(
    request_mps: float,
    max_mps: float,
    front_m: float | None,
    rear_m: float | None,
) -> float:
    """Cap the request by maximum speed and the latest distance in its direction."""
    magnitude = min(abs(request_mps), max_mps)
    if magnitude <= 0:
        return 0.0

    distance = front_m if request_mps > 0 else rear_m
    if distance is None:
        return copysign(magnitude, request_mps)

    clearance = max(distance - 0.10, 0.0)
    for gear in range(5, 0, -1):
        lower = (gear - 1) * max_mps / 5
        if gear > 1 and magnitude <= lower:
            continue
        upper = gear * max_mps / 5
        distance_ratio = min(clearance / (0.5 * gear - 0.10), 1.0)
        candidate = min(magnitude, upper * distance_ratio)
        if gear == 1 or candidate > lower:
            return copysign(candidate, request_mps)
    return 0.0
