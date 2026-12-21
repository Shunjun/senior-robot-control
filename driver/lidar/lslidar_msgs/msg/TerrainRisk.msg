# C1 body obstacle projection with its odom identity. An epoch-only
# message invalidates previous captures without providing any new ranges.
string source
uint64 generation
bool epoch_only
sensor_msgs/LaserScan scan
