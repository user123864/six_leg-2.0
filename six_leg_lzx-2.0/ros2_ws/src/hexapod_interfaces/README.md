# hexapod_interfaces

ROS 2 message contracts shared by the hexapod controller layers.

`MotorCommand` identifies a motor by its canonical joint name and carries the
five MIT-style command values: position, velocity, effort, `kp` and `kd`.
`MotorCommandArray` is an atomic command set. The controller requires exactly
one valid entry for every one of the 18 joints; array order is not significant.

CAN bus names, motor IDs and feedback CAN IDs deliberately do not appear in
these messages. Those physical mappings remain owned by `hexapod_can`.
Runtime position, velocity and effort feedback continues to use the standard
`sensor_msgs/msg/JointState` output from `joint_state_broadcaster`.
