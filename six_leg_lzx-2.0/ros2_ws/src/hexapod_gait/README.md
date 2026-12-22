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

## Standalone lift torque analysis

`tools/analyze_lift_torque.py` runs the authoritative floating-base MJCF with
the existing 8 mm / 3 s LF lift, followed by return to support. It requires
Python MuJoCo, NumPy and Matplotlib. It uses MuJoCo-native IK, Jacobians and
gravity queries to reproduce the offline controller equations; it does not
execute the C++ bridge or safety core and is not a regression of that path.

```bash
python ros2_ws/src/hexapod_gait/tools/analyze_lift_torque.py \
  --output output/simulation/lf-lift-new-run
```

The output directory must be new. Options include `--leg`, `--height` (metres),
`--duration` (seconds for lift plus lower), `--gains` and `--timestep` (seconds).
The default preserves the model's 2 ms step. Output includes all 18 actual
actuator torques and their feedforward/P/D terms in `samples.csv`, source
hashes and phase statistics in `summary.json`, plus PNG/PDF curves.
Full poses, velocities, controls and torques are also saved in `trajectory.npz`.
Add `--viewer` to open a looping 3D replay after measurement, or replay an
existing recording without recalculating it:

```bash
python ros2_ws/src/hexapod_gait/tools/view_lift_torque.py \
  --recording output/simulation/lf-lift-new-run
```

The viewer highlights the selected leg in orange and shows recorded torque
values and curves. Space pauses, R restarts, arrow keys scrub by 0.1 s and
+/- changes playback speed. Default playback is half speed. Mouse dragging
rotates the camera and scrolling zooms. Closing the window ends playback.
This is replay of saved simulation states; camera/GUI operations do not alter
the saved measurements. A desktop display is required only for the viewer.
The rise window is (1, 2.5] seconds by default; full-cycle metrics also include
the transition back to support. Signs follow canonical MJCF joint axes, and
unit gears make actuator force equal joint output torque in N*m.

This is the original floating-base support condition, not a fixed-base
suspended-leg experiment. Planned lift contact switches immediately, so
support-feedforward changes create torque transients even though the position
trajectory is smooth. The report checks actual contact force, lift in world
and body frames, saturation, tracking, Jacobian finite differences and the
trajectory derivative. Step-size comparisons are needed for contact peaks.

## Prone-to-stand gain analysis

`tools/analyze_standup.py` starts all 18 joints at zero, places the original
collision geometry just above the ground, then applies a smooth quintic
joint trajectory to the original stand keyframe. The base remains free; it
is never lifted or repositioned by the script. The default is 1 s prone hold,
12 s interpolation and 3 s standing hold. Torque is MIT PD only, with zero
feedforward and the original +/-7 N*m model limits.

```bash
python ros2_ws/src/hexapod_gait/tools/analyze_standup.py \
  --output output/simulation/new-standup-sweep
python ros2_ws/src/hexapod_gait/tools/analyze_standup.py \
  --kp 10 80 80 --kd .5 1.5 1 --duration 12 \
  --output output/simulation/new-standup-case
python ros2_ws/src/hexapod_gait/tools/view_lift_torque.py \
  --recording output/simulation/new-standup-case/selected
```

The three gain values are ordered coxa/femur/tibia and shared across six legs;
all 18 motors are measured separately. `--timestep` and `--torque-limit` allow
resolution and saturation comparisons. The default sweep tests 22 candidate
combinations and selects lower stiffness among cases meeting explicit analysis
criteria. These thresholds are recorded, not silently adjusted to make a case
pass. A failed custom case is still saved for inspection; check `passed` and
`failed_checks` in its summary before interpreting a replay as success.

Outputs include `sweep.csv/json` and a `selected/` directory with per-motor
parameters/metrics, full-rate samples, complete replay states and a plot.
Replay also displays gains and base height; L cycles LF/LM/LR/RF/RM/RR.
`scripts/development/sim_standup.sh` provides run/sweep/view shortcuts on the
current workstation, with `HEXAPOD_MUJOCO_PYTHON` as a runtime override.

The analysis defaults to a 1 ms physics step. It requires SciPy for exact
visual-mesh support audits. All 19 visual link meshes must have matching
ground collision meshes before a trial can run. Contacts on the distal
tibia mesh beyond the existing FK foot reference are counted as pad support;
proximal shank/housing contacts remain nonfoot support. The selected recording
is audited at every saved physics step for visual vertices below the plane.
Both contact and visual penetration must remain within the stated 1 mm
analysis tolerance; soft contact is not claimed to have zero penetration.
An exact XML model snapshot accompanies each new recording, so future model
edits cannot silently alter its replay geometry.

The older `20261206-zero-to-stand` results have been invalidated: disabled
tibia collision allowed about 20.6 mm visual pad penetration despite small
foot-sphere penetration. `sim_standup.sh view` now opens the collision-fixed
recording. Old invalidated recordings are explicitly rejected by the viewer.
The corrected 22-case grid left a borderline 10/80/60 candidate; its final
error exceeded 3 degrees on the finer 0.5 ms check. The additional 10/80/80,
Kd 0.5/1.5/1 candidate passed at both 1 ms and 0.5 ms and is the shortcut's
current default. The viewer displays the independently audited minimum mesh
height: negative millimetres indicate the remaining soft-contact penetration.

This is an ideal-actuator simulation; inter-leg collisions remain disabled.
At zero angle, the model first rests on coxa/femur housings. No physical initial chassis height,
transmission friction, motor bandwidth, CAN timing or thermal behavior has
been fitted. The sweep identifies candidate simulation settings, not globally
optimal gains or parameters validated for a physical robot.
