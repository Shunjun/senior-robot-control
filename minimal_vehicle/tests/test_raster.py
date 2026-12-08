import base64
import hashlib
import unittest

from senior_contracts.errors import ErrorCode
from senior_contracts.mapping import MapRefPayload
from senior_contracts.workspace import MapManifestRequest, MapTileRequest

from minimal_vehicle.raster import Geometry, Raster, RasterReads


class RasterTests(unittest.TestCase):
    def setUp(self):
        self.ref = MapRefPayload(map_id="map", reference_revision=0)
        self.geometry = Geometry(65, 1409, 0.05, -1.0, 2.0, 0.0)
        self.cells = bytearray([255] * (self.geometry.width * self.geometry.height))
        self.first = Raster.build(self.geometry, bytes(self.cells))
        self.cells[-1] = 42
        self.second = Raster.build(self.geometry, bytes(self.cells))
        self.reads = RasterReads(5)
        self.reads.select("map:3")
        self.sequence = 0

    def request(self, request_class, payload, *, source=7, active=(7, 8), epoch=5, session=None):
        self.sequence += 1
        return request_class.model_validate(
            {
                "v": 1,
                "type": "map.tile" if request_class is MapTileRequest else "map.manifest",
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

    def tile(self, raster, grid_id, read_id=None, **owner):
        request = self.request(
            MapTileRequest,
            {
                "grid_id": grid_id,
                "read_id": read_id,
                "tile_x": 2,
                "tile_y": 44,
            },
            **owner,
        )
        return self.reads.read(request, self.ref, raster)

    def read_pages(self, raster, **owner):
        manifest, error = self.manifest(raster, {}, **owner)
        self.assertIsNone(error)
        self.assertEqual(manifest.raster_version, 1)
        page = manifest.raster_page
        self.assertEqual((page.map_generation, page.offset, page.next_offset), ("map:3", 0, 128))
        final, error = self.manifest(
            raster, {"read_id": page.read_id, "offset": page.next_offset}, **owner
        )
        self.assertIsNone(error)
        self.assertIsNone(final.raster_page.next_offset)
        hashes = base64.b64decode(page.hashes) + base64.b64decode(final.raster_page.hashes)
        return page.read_id, [hashes[i : i + 32] for i in range(0, len(hashes), 32)]

    def test_full_read_and_one_changed_edge_tile(self):
        first_id, first_hashes = self.read_pages(self.first)
        second_id, second_hashes = self.read_pages(self.second, source=8)
        different = [
            i
            for i, (old, new) in enumerate(zip(first_hashes, second_hashes, strict=True))
            if old != new
        ]
        self.assertEqual((len(first_hashes), len(second_hashes), different), (135, 135, [134]))
        self.assertEqual(second_hashes[-1], hashlib.sha256(bytes([42])).digest())
        tile, error = self.tile(self.second, self.second.grid_id, second_id, source=8)
        self.assertIsNone(error)
        self.assertEqual((tile.width, tile.height, tile.cells), (1, 1, [42]))
        old, error = self.tile(self.second, self.first.grid_id, first_id)
        self.assertIsNone(error)
        self.assertEqual(old.cells, [-1])
        full_tile = self.request(
            MapTileRequest, {"grid_id": self.first.grid_id, "tile_x": 0, "tile_y": 0}
        )
        tile, error = self.reads.read(full_tile, self.ref, self.first)
        self.assertIsNone(error)
        self.assertEqual((tile.width, tile.height, len(tile.cells)), (32, 32, 1024))

    def test_source_isolation_release_and_selection_change(self):
        first_id, _ = self.read_pages(self.first)
        second_id, _ = self.read_pages(self.first, source=8)
        for owner in ({"source": 8}, {"session": "unrelated"}, {"epoch": 4}, {"source": None}):
            self.assertEqual(
                self.tile(self.first, self.first.grid_id, first_id, **owner)[1], ErrorCode.CONFLICT
            )
        self.assertIsNone(self.manifest(self.first, {"read_id": first_id, "release": True})[1])
        self.assertEqual(self.tile(self.first, self.first.grid_id, first_id)[1], ErrorCode.CONFLICT)
        self.assertIsNone(self.tile(self.first, self.first.grid_id, second_id, source=8)[1])
        retired_id, _ = self.read_pages(self.first)
        self.assertEqual(
            self.tile(self.first, self.first.grid_id, retired_id, active=(8,))[1],
            ErrorCode.CONFLICT,
        )
        self.assertEqual(
            self.tile(self.first, self.first.grid_id, retired_id)[1], ErrorCode.CONFLICT
        )
        self.reads.select("map:4")
        self.assertEqual(
            self.tile(self.first, self.first.grid_id, second_id, source=8)[1], ErrorCode.CONFLICT
        )

    def test_initial_manifest_advertises_raster_v1_before_pin(self):
        session = "browser"
        manifest, error = self.manifest(self.first, None, source=None, session=session)
        self.assertIsNone(error)
        advertised = manifest.model_dump(mode="json")
        self.assertEqual(advertised.get("raster_version"), 1)
        self.assertNotIn("raster_page", advertised)
        self.assertFalse(advertised.get("display_only", False))
        self.assertFalse(advertised.get("navigation_ready", False))
        self.assertFalse(advertised.get("waypoint_writes", False))

        pinned, error = self.manifest(self.first, {}, session=session)
        self.assertIsNone(error)
        self.assertEqual(pinned.grid_id, advertised["grid_id"])
        read_id = pinned.raster_page.read_id
        tile, error = self.tile(self.second, pinned.grid_id, read_id, session=session)
        self.assertIsNone(error)
        self.assertEqual(tile.cells, [-1])

    def test_legacy_live_read_and_bad_page(self):
        manifest, error = self.manifest(self.second, None, source=None)
        self.assertIsNone(error)
        self.assertNotIn("raster_page", manifest.model_dump())
        self.assertIsNone(self.tile(self.second, manifest.grid_id, source=None)[1])
        self.assertEqual(
            self.tile(self.second, self.first.grid_id, source=None)[1], ErrorCode.CONFLICT
        )
        pinned, _ = self.read_pages(self.second)
        self.assertEqual(
            self.manifest(self.second, {"read_id": pinned, "offset": 135})[1], ErrorCode.VALIDATION
        )
        request = self.request(MapManifestRequest, {})
        self.assertIsNone(self.reads.read(request, self.ref, self.second)[1])
        self.assertEqual(self.reads.read(request, self.ref, self.second)[1], ErrorCode.CONFLICT)
