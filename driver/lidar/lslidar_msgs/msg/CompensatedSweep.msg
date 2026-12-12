# Identity is raw.source + raw.circle. All times use the driver ROS clock.
# Circle-end body frame. Stamp is raw.end_time rounded to ns.
std_msgs/Header header
TimedSweep raw
# Fixed installation from raw.frame_id to header.frame_id.
geometry_msgs/Transform body_from_sensor
string prediction_source
uint64 prediction_version
uint32 algorithm_version
# Acquisition order, including both echoes. Coordinates in the circle-end body.
CompensatedBeam[] beams
# Hit-only virtual body scan. NaN means no hit. Never use for clearing.
sensor_msgs/LaserScan projection
