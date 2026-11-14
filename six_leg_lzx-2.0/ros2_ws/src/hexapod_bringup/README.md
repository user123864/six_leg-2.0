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

## Isolated Ubuntu validation

## Build and test

```bash
source /opt/ros/humble/setup.bash
cd /path/to/six_leg_lzx-2.0/ros2_ws
# Select only this control chain; model/gait/Pinocchio are not needed here.
rosdep check --from-paths src/hexapod_bringup src/hexapod_can \
  src/hexapod_hardware src/hexapod_controllers src/hexapod_safety \
  src/hexapod_interfaces src/hexapod_description --ignore-src
# Choose a fresh directory for every clean validation run.
run="$PWD/validation/dryrun_local_01"
mkdir -p "$run"
touch validation/COLCON_IGNORE
colcon --log-base "$run/log" build --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_bringup --cmake-args -DBUILD_TESTING=ON
source "$run/install/setup.bash"
colcon --log-base "$run/log" test --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_bringup --return-code-on-test-failure
colcon test-result --test-result-base "$run/build" --verbose
```


## MuJoCo entry

The separate entry is `ros2 launch hexapod_sim mujoco.launch.py`; it selects
`hexapod_sim/MujocoSystemHardware` using the optional `hardware_plugin` argument.
The gait entry also enables `publish_base_truth`; defaults retain dry-run.
See [hexapod_sim](../hexapod_sim/README.md) and
[hexapod_gait_ros](../hexapod_gait_ros/README.md) for build/runtime acceptance.

## Topic integration check

With the default launch running and no other command publishers, run from the
workspace in the second terminal:

```bash
python3 src/hexapod_bringup/test/check_dry_run_chain.py \
  --output "$run/dry-run-topic-results.json"
```

This manual check first verifies that `/robot_description` selects the dry-run
plugin. It derives joint names and limits from that live URDF, publishes one
complete frame in reverse joint order, and compares all 18 positions, velocities
and efforts by name. It then checks timeout zeroing and rejection of duplicate
names, out-of-range positions and negative gains. Each rejection starts from an
observed nonzero echo and requires zero output within 80 ms of the preceding
valid publish, before the default 100 ms timeout can mask rejection. A heavily
loaded machine may fail that observation deadline; inspect the saved result and
runtime logs. The JSON records actual JointState samples and any failed check.

This test requires local ROS discovery and communication. In restricted
environments, Fast DDS shared memory may still permit local checks despite UDP
errors; launch and clients must share that transport environment. The standard
CLI daemon separately needs local sockets. Record actual test results rather
than inferring success or failure from transport warnings alone. The check is
deliberately separate from ordinary `colcon test`, which does not launch the
complete ROS graph.
