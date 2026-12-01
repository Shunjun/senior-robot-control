"""Strict same-build guard v3 decoder; no old-frame/default-field fallback."""

import math
import struct
from dataclasses import dataclass
from typing import TypeAlias

LAYOUT = struct.Struct("!4sBBH24s129s129s129s129sQQQQddd17s129sQd33sddd")


PAYLOAD_FIELDS = (
    "robot_id",
    "owner_boot_id",
    "session_id",
    "request_id",
    "generation",
    "connection_epoch",
    "sequence",
    "gesture",
    "steady_deadline",
    "vx",
    "wz",
    "source_kind",
    "source_id",
    "source_epoch",
    "received_steady",
    "close_reason",
    "manual_linear",
    "manual_linear_limit",
    "degraded_linear_limit",
)


@dataclass(frozen=True)
class CommandFrame:
    """Decoded SCF3 project value; the native byte layout remains authoritative."""

    robot_id: str
    owner_boot_id: str
    session_id: str
    request_id: str
    generation: int
    connection_epoch: int
    sequence: int
    gesture: int
    steady_deadline: float
    vx: float
    wz: float
    source_kind: str
    source_id: str
    source_epoch: int
    received_steady: float
    close_reason: str
    manual_linear: float
    manual_linear_limit: float
    degraded_linear_limit: float


FramePayload: TypeAlias = tuple[
    str,
    str,
    str,
    str,
    int,
    int,
    int,
    int,
    float,
    float,
    float,
    str,
    str,
    int,
    float,
    str,
    float,
    float,
    float,
]


def command_payload(message: CommandFrame) -> FramePayload:
    return (
        message.robot_id,
        message.owner_boot_id,
        message.session_id,
        message.request_id,
        message.generation,
        message.connection_epoch,
        message.sequence,
        message.gesture,
        message.steady_deadline,
        message.vx,
        message.wz,
        message.source_kind,
        message.source_id,
        message.source_epoch,
        message.received_steady,
        message.close_reason,
        message.manual_linear,
        message.manual_linear_limit,
        message.degraded_linear_limit,
    )


def _integer(value: object) -> int:
    if not isinstance(value, int):
        raise ValueError("guard frame integer")
    return value


def _real(value: object) -> float:
    if not isinstance(value, float):
        raise ValueError("guard frame number")
    return value


def _bytes(value: object) -> bytes:
    if not isinstance(value, bytes):
        raise ValueError("guard frame bytes")
    return value


def _text(value: bytes) -> str:
    end = value.find(b"\0")
    if end < 0 or any(value[end:]):
        raise ValueError("noncanonical frame string")
    return value[:end].decode("utf-8", errors="strict")


def decode_frame(packet: bytes) -> tuple[int, bytes, CommandFrame]:
    if len(packet) != LAYOUT.size:
        raise ValueError("guard frame length")
    fields: tuple[object, ...] = LAYOUT.unpack(packet)
    (
        magic,
        version,
        kind,
        length,
        gid,
        robot,
        boot,
        session,
        request,
        generation,
        epoch,
        sequence,
        gesture,
        deadline,
        vx,
        wz,
        source_kind,
        source_id,
        source_epoch,
        received,
        reason,
        manual_linear,
        manual_linear_limit,
        degraded_linear_limit,
    ) = fields
    if magic != b"SCF3" or version != 3 or length != LAYOUT.size or kind not in (0, 1, 2, 3, 4):
        raise ValueError("guard frame version/type")
    if not all(
        math.isfinite(x)
        for x in (
            _real(deadline),
            _real(vx),
            _real(wz),
            _real(received),
            _real(manual_linear),
            _real(manual_linear_limit),
            _real(degraded_linear_limit),
        )
    ):
        raise ValueError("guard frame number")
    msg = CommandFrame(
        robot_id=_text(_bytes(robot)),
        owner_boot_id=_text(_bytes(boot)),
        session_id=_text(_bytes(session)),
        request_id=_text(_bytes(request)),
        generation=_integer(generation),
        connection_epoch=_integer(epoch),
        sequence=_integer(sequence),
        gesture=_integer(gesture),
        steady_deadline=_real(deadline),
        vx=_real(vx),
        wz=_real(wz),
        source_kind=_text(_bytes(source_kind)),
        source_id=_text(_bytes(source_id)),
        source_epoch=_integer(source_epoch),
        received_steady=_real(received),
        close_reason=_text(_bytes(reason)),
        manual_linear=_real(manual_linear),
        manual_linear_limit=_real(manual_linear_limit),
        degraded_linear_limit=_real(degraded_linear_limit),
    )
    return _integer(kind), _bytes(gid), msg
