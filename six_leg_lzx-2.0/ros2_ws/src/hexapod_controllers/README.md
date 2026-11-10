# hexapod_controllers

`MotorCommandController` is the ROS 2 command boundary for all 18 motors. It
subscribes to `~/commands` using `hexapod_interfaces/msg/MotorCommandArray` and
claims five command interfaces per joint: position, velocity, effort, `kp` and
`kd`.

Safety and contract rules:

- commands are addressed by canonical joint name, not array index or CAN ID;
- every message must contain all 18 joints exactly once;
- unknown, duplicate, missing and non-finite commands are rejected and clear
  the previous command;
- commands outside the canonical URDF position/velocity/effort bounds or MIT
  gain bounds are rejected through hexapod_safety and clear the previous command;
- the configured command timeout defaults to 0.1 seconds;
- before the first valid command, after timeout and during deactivation, all
  90 command values are set to zero;
- the subscriber transfers validated commands to the 500 Hz update loop via a
  realtime buffer.

The plugin name is `hexapod_controllers/MotorCommandController`. When loaded as
`motor_command_controller`, its input topic is
`/motor_command_controller/commands`.

The controller integrates the standalone safety command checks. Full feedback,
IMU, emergency-stop and hardware-disable supervision requires the runtime
adapter described in hexapod_safety/README.md.
