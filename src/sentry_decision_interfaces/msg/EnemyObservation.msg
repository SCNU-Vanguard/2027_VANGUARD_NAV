# Simulation/perception adapter input. Publish continuously; stale data never permits fire.
# header.stamp uses ROS time; future or stale observations are rejected.
std_msgs/Header header
bool detected
bool aim_aligned
float32 confidence
