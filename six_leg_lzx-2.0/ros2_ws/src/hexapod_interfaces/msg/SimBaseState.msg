# Simulation truth, not an IMU or state estimate.
# header stamp: controller wall/ROS time; frame_id: world (Z up).
# pose: base_link origin in world, quaternion rotates base_link into world.
# twist: BOTH linear and angular components in child_frame_id (base_link).
std_msgs/Header header
string child_frame_id
float64 simulation_time
geometry_msgs/Pose pose
geometry_msgs/Twist twist
