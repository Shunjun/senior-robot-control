# Same index as raw.beams. State uses TimedBeam constants. Ignore geometry if invalid.
uint8 state
bool geometry_valid
float64 origin_x
float64 origin_y
float64 origin_yaw
float64 endpoint_x
float64 endpoint_y
# Estimated errors in m and rad. Position already includes yaw and lever arm.
float64 position_uncertainty
float64 yaw_uncertainty
