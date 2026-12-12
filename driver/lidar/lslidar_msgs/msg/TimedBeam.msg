# Acquisition order, both echoes preserved. Angles in radians, times in ROS seconds.
uint64 packet
uint8 group
uint8 echo
uint16 start_angle
uint16 end_angle
uint16 raw_mm
uint8 intensity
float64 angle
float64 received_at
float64 time
# Older-side reception-based latency estimate, NOT a hardware error bound.
# Modeled acquisition interval: [time - time_uncertainty, received_at].
# No symmetric future uncertainty is implied. time is the nominal estimate.
float64 time_uncertainty
uint8 UNKNOWN=0
uint8 HIT=1
uint8 CLEAR=2
uint8 state
