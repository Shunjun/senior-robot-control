# 3cm odom_combined lattice. Stamp and previous in ROS nanoseconds.
string source
uint64 generation
int64 stamp
int64 previous
int64 datum
int32 origin_x
int32 origin_y
# dx bits 0..8, dy bits 9..17. Bits 18+ hold a cell class.
# Live only: 4 measured surface (capability unknown), 5 occluded, 6 risk.
# Live 7 measured member of a calibrated disk, 8 previously certified
# member outside this view in the same odom patch. Neither is a disk centre.
# Live 1 calibrated disk centre, 3 edge, 6 includes excess grade or low headroom.
# Stable only after repeated measurements: 1 supported, 2 impassable, 3 edge.
# A newer confirmed class replaces an older one. Missing cells never erase.
# An absent live sample is unknown. Each live frame replaces the prior view.
uint32[] cells
