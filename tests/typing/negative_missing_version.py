from senior_contracts.mapping import MapRefPayload
from senior_contracts.workspace import MapOrigin

from vehicle_core.map_messages import VersionedManifestReply

reply = VersionedManifestReply(  # expect: call-arg
    map_ref=MapRefPayload(map_id="yard", reference_revision=1),
    grid_id="grid",
    width=1,
    height=1,
    resolution=0.1,
    origin=MapOrigin(x=0.0, y=0.0, yaw=0.0),
    tile_size=32,
)
