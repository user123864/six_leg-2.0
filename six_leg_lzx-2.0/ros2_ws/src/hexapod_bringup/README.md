# hexapod_bringup

Runtime orchestration for the ROS 2 Humble hexapod stack.

The two controllers are initialized in order by one spawner: first the state
broadcaster, then the motor command controller. Only a successful spawner exit
emits `HEXAPOD_CONTROLLERS_READY`; a failed exit shuts down this launch. This
avoids reporting startup success from the first joint-state message alone.

The initial `control.launch.py` starts:

1. `robot_state_publisher` with the canonical Xacro description;
2. `controller_manager` at 500 Hz;
3. `hexapod_hardware/HexapodSystemHardware` in mandatory dry-run mode;
4. `joint_state_broadcaster` for all 18 joints and their position, velocity and
   effort state interfaces;
5. `hexapod_controllers/MotorCommandController`, which accepts complete named
   18-motor commands and claims position, velocity, effort, `kp` and `kd`.

No CAN frame is transmitted at this stage. Commands are only looped back to the
position, velocity and effort state interfaces by the dry-run hardware plugin.
When explicitly launched with `hardware_dry_run:=false`, the hardware plugin
accepts only `vcanN` interface names and uses the real motor codec and dual-bus
manager without accessing physical CAN devices.

## Build and test

```bash
source /opt/ros/humble/setup.bash
cd /mnt/hgfs/six_leg_lzx-2.0/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to hexapod_bringup
colcon test --packages-select hexapod_controllers hexapod_hardware hexapod_bringup
colcon test-result --verbose
```

## Safe dry-run launch

```bash
source install/setup.bash
ros2 launch hexapod_bringup control.launch.py
```

Virtual CAN mode is explicit:

```bash
ros2 launch hexapod_bringup control.launch.py \
  hardware_dry_run:=false \
  hardware_left_can_interface:=vcan0 \
  hardware_right_can_interface:=vcan1
```

In a second terminal:

```bash
source /opt/ros/humble/setup.bash
source /mnt/hgfs/six_leg_lzx-2.0/ros2_ws/install/setup.bash
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 control list_controllers
ros2 topic echo --once /joint_states
```

Expected state: `HexapodSystem`, `joint_state_broadcaster` and
`motor_command_controller` are active. The motor controller owns all 90 command
interfaces; without a valid command they remain zero due to the timeout rule.
