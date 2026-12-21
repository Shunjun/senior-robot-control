# Indexed exactly like sweep.raw.beams. Never infer a use from raw.state.
# Frozen exception for a filtered in-body UNKNOWN paired with an external HIT.
bool body_return
# Planar lidar evidence without a measured surface. No depth clearance claim.
bool lidar_only
bool selected
bool attitude
bool ground
bool match
bool hit
bool obstacle
# Half-open horizontal metres from compensated origin. Zero means no grant.
float64 free_m
float64 revoke_m
# Depth alignment frame in ROS ns. Zero stamp/datum means unresolved.
int64 stamp
int64 datum
uint64 generation
