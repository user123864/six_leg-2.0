# hexapod_sim

Validated on 2026-11-14 with project-local MuJoCo **3.11.0**: the plugin builds
and the ROS topic acceptance observes physical joint response, tracking error
and zero actual actuator torque after command timeout. Default dry-run also
passes. See the [installation and validation report](../../../docs/mujoco-installation-2026-11-14.md).

Headless ROS 2 Humble / MuJoCo hardware plugin. The explicit entry is
`ros2 launch hexapod_sim mujoco.launch.py`. It reuses the existing
MotorCommandController, 500 Hz controller manager and joint_state_broadcaster.
The original bringup defaults and virtual CAN restriction are retained.

## Dependencies and clean build

An actual MuJoCo **3.11.0 C SDK**, including `include/mujoco/mujoco.h` and
`lib/libmujoco.so*`, is required. Python bindings are not used at runtime.
The `include/` and `libmujoco.so.3.11.0` inside an official Python wheel can also
serve as the SDK root. Both the headers and shared library must be the same
version. CMake does not download anything or silently omit the plugin.
The source retains the older 3.3.x API branch; this environment's completed
regression uses 3.11.0. Scalar actuator IDs, control addresses and force-output
addresses are validated separately for the newer API.

```bash
source /opt/ros/humble/setup.bash
cd /path/to/six_leg_lzx-2.0/ros2_ws
run="$PWD/validation/mujoco_local_01"  # use a new directory for a clean build
sdk="$PWD/../third_party/mujoco-3.11.0/mujoco"
mkdir -p "$run"
touch validation/COLCON_IGNORE
colcon --log-base "$run/log" build --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_sim --cmake-args -DBUILD_TESTING=ON \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo -DMUJOCO_ROOT="$sdk"
source "$run/install/setup.bash"
colcon --log-base "$run/log" test --base-paths src \
  --build-base "$run/build" --install-base "$run/install" \
  --packages-up-to hexapod_sim --return-code-on-test-failure
colcon test-result --test-result-base "$run/build" --verbose
ros2 launch hexapod_sim mujoco.launch.py
```

The SDK's library directory is recorded in the plugin's install RPATH; keep
the selected SDK available there. The standard ROS dependencies are declared
in package.xml; the separately installed MuJoCo SDK is located by CMake.

One way to obtain matching headers/library on a network-enabled Ubuntu host is
to unpack the [official MuJoCo 3.11.0 wheel](https://pypi.org/project/mujoco/3.11.0/)
into a project-local directory (no system install):

```bash
python3 -m pip install --only-binary=:all: --no-deps \
  --target "$PWD/../third_party/mujoco-3.11.0" mujoco==3.11.0
sdk="$PWD/../third_party/mujoco-3.11.0/mujoco"
ls "$sdk/include/mujoco/mujoco.h" "$sdk/libmujoco.so.3.11.0"
# Pass -DMUJOCO_ROOT="$sdk" to the build above.
```

The runtime plugin does not import that wheel's Python bindings. Its optional
Python/GUI dependencies are therefore not needed for this C++ headless path.

## Physics and interfaces

The plugin resolves `hexapod_description` through the installed ament index
and loads `mujoco/hexapod_dynamic.xml` with its existing relative mesh directory.
It validates the canonical 18-joint hardware order, five command and three state
interfaces, unique MuJoCo joint/actuator names and their transmission pairing,
hinge/torque-motor types, unit gears, stand keyframe and matching safety limits.
MuJoCo storage addresses are obtained by name, never by assuming that a floating
base occupies the first joint command slots.

Each controller cycle follows `read -> controller update -> write`:

- `read` exports the latest integrated `qpos`, `qvel`, and `actuator_force`.
- `write` checks finite values and command limits, computes
  `tau = kp*(q_des-q) + kd*(dq_des-dq) + tau_ff` from current MuJoCo state,
  clamps the total to the verified actuator/safety range **[-7, 7] N*m**,
  then calls `mj_step` once with the model's fixed **0.002 s** timestep.
- The next `read` exposes that physical step's result. `effort` is the motor's
  MuJoCo `actuator_force`, with a validated unit joint gear, in N*m. It excludes
  passive/contact/gravity forces and is not the feedforward or desired torque.
- Invalid commands, non-finite computed forces, integration warnings and
  unexpected simulation time resets produce explicit errors and zero control;
  faults require lifecycle reconfiguration. This is not full SafetySupervisor.

The launch uses wall time (`use_sim_time=false`). No `/clock`, viewer, background
physics thread or catch-up loop is started. Measured wall-period jitter does not
alter the 2 ms physical step; simulation speed follows the number of completed
controller cycles, and may lag wall time under load. 500 Hz remains a requested
update rate, not a real-time performance guarantee.

Configure restores the model's **stand** keyframe. During startup physics waits
for the first command with nonzero kp, kd or feedforward. This preserves stand
while controllers and clients discover each other. Once started, physics keeps
advancing even when commands time out. The unchanged MotorCommandController
zeros all five command fields after 100 ms; this removes actuator torque and
allows passive falling/motion. It does not reset positions or velocities.

## Actual ROS acceptance

In a second terminal, source the same install and run with no other command
publisher:

```bash
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 control list_controllers
ros2 topic echo --once /joint_states sensor_msgs/msg/JointState
python3 src/hexapod_sim/tools/check_mujoco_chain.py --output-dir "$run/mujoco-topics"
```

The manual check verifies active hardware/controllers, interface counts, all 18
unique names and the initial stand state. It continuously publishes complete
reversed-order named commands at 50 Hz, changes only `lf_coxa_joint` by +0.08 rad,
records physical response/tracking error, verifies nonzero actuator force before
stopping, and checks that all actuator forces zero after the command timeout.
`commands.json` records commanded positions and gains; `joint_states.csv` records
actual position, velocity and actuator force for every joint; `result.json`
records assertions and summary values. A pass requires actual response and zero
force samples. Ordinary `colcon test` does not start this ROS graph.

For an automatic launch/check/shutdown of both modes in one environment:

```bash
python3 src/hexapod_sim/tools/run_ros_validation.py \
  --mode all --output-dir "$run/runtime"
```

`--mode mujoco` and `--mode dry-run` select one graph. Logs and process return
codes are saved separately. The runner returns nonzero if any check or launch
fails; do not treat a failed MuJoCo launch as a passed physics check.

The C++ hardware test independently advances the actual MuJoCo engine and
compares all plugin feedback against it. It also covers startup, zero torque,
invalid commands and malformed interfaces. It requires the real SDK.

For the dry-run regression, stop MuJoCo, launch the original
`ros2 launch hexapod_bringup control.launch.py`, then reuse
`python3 src/hexapod_bringup/test/check_dry_run_chain.py --output "$run/dry-run.json"`.

In socket-restricted environments, default CLI daemon queries may fail while
local Fast DDS shared memory still works. Keep launch and clients in one
execution environment and inspect actual results; do not infer a pass from
successful process startup alone.

IMU, state estimation, full safety supervision, WBC/MPC,
GUI visualization and real CAN operation are outside this package's scope.

## Optional base truth for gait

`mujoco.launch.py publish_base_truth:=true` additionally publishes
`hexapod_interfaces/SimBaseState` on `/hexapod_sim/base_state` from hardware
read. Default false leaves the original single-joint/dry-run path unchanged.
No extra ros2_control state interfaces are added (still 54).
Pose is world/base_link; both twist components are base-frame; header uses ROS
system time, and simulation_time records physical seconds. See
[hexapod_gait_ros](../hexapod_gait_ros/README.md) for the precise contract and
explicit gait launch. The truth output is not IMU data.
