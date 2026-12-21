"""Binary map.manifest replies on the existing controller-scoped workspace lane."""

from struct import Struct

from senior_contracts.responses import MapManifestSuccess, TypedResponseEnvelope
from senior_contracts.wire import MAX_MESSAGE_BYTES, serialize_envelope, validate_frame

DUAL_CELLS = bytes((depth << 4) | lidar for depth in range(4) for lidar in range(5))
MAGIC = b"MVG1"
_PREFIX = Struct(">4sII")  # JSON byte length, exclusive tile frontier
_INDEX = Struct(">I")


def encode_batch(
    response: TypedResponseEnvelope, tiles: tuple[bytes, ...], indices: list[int]
) -> bytes:
    header = serialize_envelope(response)
    body = bytearray()
    end = len(tiles)
    for index in indices:
        tile = tiles[index]
        if _PREFIX.size + len(header) + len(body) + _INDEX.size + len(tile) > MAX_MESSAGE_BYTES:
            if not body:
                raise ValueError("tile does not fit in workspace frame")
            end = index
            break
        body.extend(_INDEX.pack(index))
        body.extend(tile)
    return _PREFIX.pack(MAGIC, len(header), end) + header + body


def decode_batch(raw: bytes, robot: str) -> TypedResponseEnvelope:
    """Validate framing and tile boundaries before routing the original bytes."""
    if not _PREFIX.size <= len(raw) <= MAX_MESSAGE_BYTES:
        raise ValueError("invalid batch size")
    magic, length, end = _PREFIX.unpack_from(raw)
    pos = _PREFIX.size + length
    if magic != MAGIC or pos > len(raw):
        raise ValueError("invalid batch header")
    reply = validate_frame(raw[_PREFIX.size : pos], robot)
    if not isinstance(reply, TypedResponseEnvelope) or not isinstance(
        reply.payload, MapManifestSuccess
    ):
        raise ValueError("not a raster reply")
    data = reply.payload.data
    batch = data.raster_batch
    if not batch or data.robot_id != robot or data.raster_page is not None:
        raise ValueError("invalid batch identity")
    if data.raster_version == 3 and data.resolution != 0.03:
        raise ValueError("invalid dual-layer resolution")
    size = data.tile_size
    columns = (data.width + size - 1) // size
    if not batch.offset < end <= columns * ((data.height + size - 1) // size):
        raise ValueError("invalid batch range")
    expected = batch.offset
    while pos < len(raw):
        if pos + _INDEX.size > len(raw):
            raise ValueError("truncated tile index")
        index = _INDEX.unpack_from(raw, pos)[0]
        if not expected <= index < end or (batch.base_grid_id is None and index != expected):
            raise ValueError("invalid tile order")
        row, col = divmod(index, columns)
        pos += _INDEX.size
        start = pos
        pos += min(size, data.width - col * size) * min(size, data.height - row * size)
        if data.raster_version == 3 and raw[start:pos].translate(None, DUAL_CELLS):
            raise ValueError("invalid dual-layer tile")
        expected = index + 1
    if pos != len(raw) or (batch.base_grid_id is None and expected != end):
        raise ValueError("incomplete raster batch")
    return reply
