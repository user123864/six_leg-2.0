# hexapod_gait

C++17 / Eigen tripod scheduling and base-frame foot references. The neutral
stance is supplied by the caller from the canonical robot model.

The core provides standing, a smooth single-leg lift, and a tripod gait with
LF/LR/RM in one group and LM/RF/RR in the other. Inputs use m/s and rad/s.
Outputs contain foot position, velocity and planned contact. The library's
joint-space consumer calls hexapod_model separately.

Runtime velocity commands pass through three exactly integrated cascaded
first-order filters. The same filters smoothly activate and deactivate the
periodic foot motion. The default per-stage time constant is 0.12 s.
Command filtering deliberately delays changes, and emergency stops must bypass
this gait generator through the safety gate.

Stance trajectories use inverse SE(2) body motion. Swing trajectories match
stance position, velocity and acceleration at both endpoints and add a smooth
vertical clearance profile. A common stride scale preserves the requested
turning geometry when the maximum foot travel is exceeded. Runtime reference
velocities include activation and command-filter dynamics through central
differentiation. After a zero command, a 1e-10 filter residual is snapped to
exact standing.

Config defaults are 0.5 Hz, 0.65 stance duty factor, 0.01 m clearance and 0.04 m
maximum stance travel. These are initial software settings to validate for the
robot. The supported frequency range is (0, 2] Hz, duty factor [0.5, 0.9] and
update dt (0, 0.02] s. Frequency, duty factor and neutral stance are fixed for an
instance. Create/reset instances while stopped when changing those properties.

## Build

```bash
cd ros2_ws
colcon build --packages-up-to hexapod_gait
colcon test --packages-select hexapod_gait
```

Standalone:

```bash
cmake -S ros2_ws/src/hexapod_gait -B /tmp/hexapod-gait-build
cmake --build /tmp/hexapod-gait-build
ctest --test-dir /tmp/hexapod-gait-build --output-on-failure
```

Link `hexapod_gait::hexapod_gait` after `find_package(hexapod_gait REQUIRED)`.

## C++ use

```cpp
#include <hexapod_gait/tripod_gait.hpp>
#include <hexapod_model/robot_model.hpp>

// Supply the actual standing joint angles from the caller's measured/reference
// posture in canonical URDF coordinates, rather than legacy motor coordinates.
hexapod_gait::FootPositions neutral;
for (int leg = 0; leg < 6; ++leg) {
  neutral[leg] = model.forward_kinematics(
    static_cast<hexapod_model::Leg>(leg), standing_joints.segment<3>(leg * 3));
}
hexapod_gait::TripodGait gait(neutral);
const auto reference = gait.update(0.002, {0.008, 0.0, 0.0});
// reference.feet[leg].position/velocity are expressed in base_link.
// The joint-space controller solves IK and passes its commands to safety.
```

`reset()` immediately resets phase and filters; call it with the consumer
stopped. Use zero velocity commands for a smooth return to neutral. The
single-leg lift sampler is independent of the walking filter state and should
be selected by the consumer while standing.

## Offline dynamic validation

Enable `HEXAPOD_GAIT_BUILD_OFFLINE=ON` with hexapod_model and hexapod_safety
available to CMake. Python needs NumPy, MuJoCo (validated with 3.11.0) and xacro.

```bash
python ros2_ws/src/hexapod_gait/tools/validate_mujoco.py \
  --bridge /tmp/hexapod-gait-build/gait_offline_bridge \
  --description ros2_ws/src/hexapod_description
```

The adapter uses the existing floating-base MJCF, 2 ms physics, actual URDF
joint coordinates, model IK/Jacobians, and ideal simulation joint/base feedback.
A basic quasi-static vertical support-force feedforward plus MIT PD serves as
the offline baseline. It is separate from the gait library and is not a WBC or
MPC implementation. Motor torque demand passes through the real safety core
before MuJoCo receives it. No ROS node, CAN transport or physical motor is used.

The headless adapter starts armed only because running the offline test requests
that synthetic operation. It never automatically resets a safety fault. Fault
injections check emergency stop, one stale motor, an invalid command and failed
IK, including all-zero output and the retained latch.

Planned contact describes the reference schedule and does not establish actual
ground contact. Hardware deployment needs state estimation, live command and
feedback adapters, hardware disable handling, target timing measurements and
ROS 2 integration tests.

The current nominal regression uses 8 mm foot clearance and an 8 mm/s forward
request for six seconds, followed by a smooth stop. Its validation-only MIT
gains are loaded per canonical joint from config/offline_gains.json. The default
file explicitly records the previously validated kp=60, kd=1.5 regression
baseline for every joint. Each joint can be changed independently with --gains
path/to/gains.json. Individual physical gain tuning remains a separate task.
All joint torque demands are checked against 7 N*m.
It checks physical lift, forward progress, joint tracking, body height and tilt.
The ideal flat-ground simulation is the tested domain of this baseline.

The gain file requires schema_version=1 and a gains object naming all 18 joints.
Each entry contains numeric kp and kd. Missing, duplicate or unknown names,
non-finite values and gains outside the safety bounds are rejected before the
synthetic arm. Every active bridge response is checked against the loaded gains.
The report lists per-joint feedforward and total torque ranges, since each joint
has its own reference, feedback error and load even when gains are shared.
The nonuniform-gain regression uses different coxa/femur/tibia values to check
parameter routing through the actual MuJoCo loop. Those test values are fixtures,
with no claim of optimal or hardware-calibrated gains.

## Shared model control / ROS simulation

`HEXAPOD_GAIT_BUILD_MODEL_CONTROL` defaults ON in ROS and OFF standalone.
The exported `hexapod_gait::joint_space_control` target provides `neutral_feet`,
strict named `load_joint_gains`, and `JointSpaceControl::compute`. Offline and
ROS adapters share the same seeded IK, damped Jacobian velocity, support-force
and gravity feedforward, and per-joint gains. The caller must reject `!ik_ok`
and invalid commands before publication. `periodic_support=false` preserves
the offline single-leg lift weighting. The original offline line protocol and
safety regression remain available with `HEXAPOD_GAIT_BUILD_OFFLINE=ON`.

See [hexapod_gait_ros](../hexapod_gait_ros/README.md) for the MuJoCo-only
ROS entry, input watchdogs and observed standing/walking/stopping results.
