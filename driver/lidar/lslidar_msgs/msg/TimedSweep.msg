# Raw acquisition stream, never reconstructed from LaserScan bins.
string source
string frame_id
uint64 circle
# Actual driver LaserScan length, including high-precision rounding.
uint16 projection_bins
# Reception time of the packet containing the next zero crossing.
float64 end_time
TimedBeam[] beams
