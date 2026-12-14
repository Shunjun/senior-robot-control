import hashlib
import unittest

from senior_contracts.errors import ErrorCode
from senior_contracts.mapping import MapRefPayload
from senior_contracts.workspace import MapManifestRequest

from minimal_vehicle.raster import Geometry, Raster, RasterReads


class RasterTests(unittest.TestCase):
    def setUp(self):
        self.ref = MapRefPayload(map_id="map", reference_revision=0)
        self.geometry = Geometry(65, 1409, 0.05, -1.0, 2.0, 0.0)
        self.cells = bytearray([255] * (self.geometry.width * self.geometry.height))
        self.first = Raster.build(self.geometry, bytes(self.cells))
        self.cells[-1] = 42
        self.second = Raster.build(self.geometry, bytes(self.cells), self.first)
        self.reads = RasterReads(5)
        self.reads.select("map:3")
        self.sequence = 0

    def request(self, request_class, payload, *, source=7, active=(7, 8), epoch=5, session=None):
        self.sequence += 1
        return request_class.model_validate(
            {
                "v": 1,
                "type": "map.manifest",
                "robot_id": "robot",
                "session_id": session or f"session-{source}",
                "connection_epoch": 5,
                "request_id": str(self.sequence),
                "seq": self.sequence,
                "expires_at": 1.0,
                "payload": {"map_ref": self.ref.model_dump(), **payload},
                "raster_owner": {
                    "epoch": epoch,
                    "controller_generation": source,
                    "sequence": self.sequence,
                    "active_controllers": list(active),
                }
                if source is not None
                else None,
            }
        )

    def manifest(self, raster, cursor, **owner):
        fields = {} if cursor is None else {"raster_read": cursor}
        return self.reads.read(self.request(MapManifestRequest, fields, **owner), self.ref, raster)

    def test_full_read_and_one_changed_edge_tile(self):
        full, error = self.manifest(self.first, {})
        self.assertIsNone(error)
        self.assertEqual(full.indices, list(range(135)))
        read_id = full.manifest.raster_batch.read_id
        tail, error = self.manifest(self.second, {"read_id": read_id, "offset": 134})
        self.assertIsNone(error)
        self.assertEqual(tail.tiles[-1], bytes([255]))
        self.assertIsNone(self.manifest(self.second, {"read_id": read_id, "release": True})[1])
        delta, error = self.manifest(self.second, {"base_grid_id": self.first.grid_id})
        self.assertIsNone(error)
        self.assertEqual(delta.indices, [134])
        self.assertEqual(delta.tiles[-1], bytes([42]))
        self.assertIs(delta.tiles[0], full.tiles[0])
        self.assertEqual(self.second.hashes[-32:], hashlib.sha256(bytes([42])).digest())

    def test_source_isolation_release_and_selection_change(self):
        first, _ = self.manifest(self.first, {})
        second, _ = self.manifest(self.first, {}, source=8)
        cursor = {"read_id": first.manifest.raster_batch.read_id}
        for owner in ({"source": 8}, {"session": "unrelated"}, {"epoch": 4}, {"source": None}):
            self.assertEqual(self.manifest(self.first, cursor, **owner)[1], ErrorCode.CONFLICT)
        self.assertEqual(
            self.manifest(self.first, dict(cursor, offset=135))[1], ErrorCode.VALIDATION
        )
        self.assertIsNone(self.manifest(self.first, dict(cursor, release=True))[1])
        self.assertEqual(self.manifest(self.first, cursor)[1], ErrorCode.CONFLICT)
        other = {"read_id": second.manifest.raster_batch.read_id}
        self.assertIsNone(self.manifest(self.first, other, source=8)[1])
        self.reads.select("another")
        self.assertEqual(self.manifest(self.first, other, source=8)[1], ErrorCode.CONFLICT)
