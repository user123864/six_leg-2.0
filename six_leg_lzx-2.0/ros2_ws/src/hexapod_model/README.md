# hexapod_model

C++17 / Eigen / Pinocchio model library for the canonical ROS 2 Humble hexapod.
It loads expanded URDF XML and uses the description's actual transforms, joint
axes, fixed foot frames and inertias. The legacy Python kinematics and its
millimetre geometry serve as references during migration.

## Coordinates and ordering

- All distances are metres, angles radians, masses kg and torques N*m.
- Joints follow `hexapod_description/config/joint_order.yaml`.
- Feet follow LF, LM, LR, RF, RM, RR.
- `RobotState::base_position` is the base origin in world coordinates.
- `base_orientation` rotates a vector from base to world. Eigen stores its
  coefficients in x/y/z/w order. Inputs must be unit quaternions within 1e-6.
- Base linear velocity and angular velocity are both expressed in the base.
- Generalized velocity order is [base linear (3), base angular (3), joints (18)].
  Accelerations are time derivatives of these velocity coordinates.
- Joint angles use URDF zero positions and axes. Motor-side direction and
  calibration mappings belong at the hardware/legacy adaptation boundary.
- FK and IK targets and 3x3 leg Jacobians are expressed relative to `base_link`.
- Full contact positions, velocities, 18x24 Jacobians and `Jdot*v` use world axes.

`Dynamics` uses the same generalized ordering:

```text
M(q) * a + h(q,v) = [0(6); joint_torques] + J(q)^T * contact_forces
```

Gravity is world [0, 0, -9.81]. The output includes a separate gravity vector,
world center of mass and total mass. These are rigid-body quantities. Friction,
actuator armature and MIT servo gains are handled by the actuator/simulation
layer. In MuJoCo, base translational velocity uses world axes, so it must be
converted before exchanging generalized quantities with this library.

## C++ use

Expand the canonical Xacro through the existing robot-description launch path,
then pass its `robot_description` XML to the constructor. For offline use:

```bash
xacro "$(ros2 pkg prefix hexapod_description)/share/hexapod_description/urdf/hexapod.urdf.xacro" > /tmp/hexapod.urdf
```

```cpp
#include <hexapod_model/robot_model.hpp>

auto model = hexapod_model::RobotModel::from_urdf_file("/tmp/hexapod.urdf");
const Eigen::Vector3d angles(0.0, -0.3, 1.0);
const auto foot = model.forward_kinematics(hexapod_model::Leg::LF, angles);
const auto jacobian = model.leg_jacobian(hexapod_model::Leg::LF, angles);
const auto solution = model.inverse_kinematics(
  hexapod_model::Leg::LF, foot + Eigen::Vector3d(0, 0, 0.005), angles);

hexapod_model::RobotState state;
state.base_position.z() = 0.25;
const auto kinematics = model.kinematics(state);
const auto dynamics = model.dynamics(state);
```

Link consumers to the exported `hexapod_model::hexapod_model` target after
`find_package(hexapod_model REQUIRED)`.

The IK solver uses a seed, damped least squares, bounded steps, URDF joint limits
and a backtracking line search. Inspect `converged()`, `status` and
`position_error` before applying its output. A failed local solve returns its
best bounded iterate and does not prove global unreachability. Continuity is
local to the supplied seed. Exact singular configurations may stall.

A model instance reuses Pinocchio scratch storage. Use one instance per control
thread. Construction and iterative IK run outside the real-time loop. Measure
kinematics/dynamics execution time and allocation behavior on the target CPU
before integrating a 500 Hz controller.

## Build and test in ROS 2

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to hexapod_model
source install/setup.bash
colcon test --packages-select hexapod_model
colcon test-result --verbose
```

For an additional independent MuJoCo comparison, install Python MuJoCo in the
test interpreter and rebuild with `-DHEXAPOD_MODEL_TEST_MUJOCO=ON`.

The default C++ checks cover all six leg Jacobians, seeded IK, unreachable
targets, joint limits, world/base transforms, foot velocities, `Jdot*v`,
mass symmetry/positive definiteness, gravity and invalid inputs. The optional
MuJoCo test compares five floating-base states against the existing MJCF,
including the full mass matrix and velocity-dependent effects. It removes
MuJoCo armature/damping for the rigid-body comparison and accounts for the
different base velocity conventions. Tolerances allow the rounded MJCF hinge
quaternions and inertia eigenvalues.

## Standalone validation

With Pinocchio, Eigen, Python xacro and PyYAML installed:

```bash
cmake -S ros2_ws/src/hexapod_model -B /tmp/hexapod-model-build -DBUILD_TESTING=ON
cmake --build /tmp/hexapod-model-build
ctest --test-dir /tmp/hexapod-model-build --output-on-failure
```

Add `-DHEXAPOD_MODEL_TEST_MUJOCO=ON` to enable the optional comparison.
`HEXAPOD_DESCRIPTION_DIR` can point at an installed description package's share
directory. Source sibling lookup is the standalone default.
