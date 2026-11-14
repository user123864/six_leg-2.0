# hexapod_safety

C++17 safety checks and a deterministic fault supervisor. The core uses the C++
standard library and can be compiled and tested on Windows without ROS.

## Implemented boundaries

- Whole-frame command checks for finite values and all five servo fields.
- Position, velocity and effort defaults match the canonical 18-joint URDF.
  Gain bounds match the MIT codec: kp in [0, 500], kd in [0, 5].
- Per-motor feedback availability, age, finite values and joint limits.
- Estimated MIT torque from command and feedback, bounded by the joint effort
  limit: kp*(q_des-q) + kd*(dq_des-dq) + effort.
- IMU availability, age, quaternion validity and body tilt relative to world up.
- Communication failure input, emergency stop and monotonic-clock validation.
- Latched faults, explicit reset/arm, and a fresh post-reset command requirement.

The default command, feedback and IMU timeouts are 100 ms. Feedback position
limits allow a 0.02 rad margin. The 45-degree tilt threshold and feedback margin
are provisional settings to validate for this robot. All thresholds can be
changed through the constructor's `Config`. The default supervisor requires
both joint feedback and IMU. It waits disarmed while required startup data is
missing.

## Runtime integration status

The existing `hexapod_controllers::MotorCommandController` calls
`check_command()` after validating joint names and restoring canonical order.
An out-of-range command clears its realtime command buffer, using the existing
all-zero output rule. The ROS input topic and message fields are unchanged.

The full `SafetySupervisor` is a separately callable C++ core. Feedback/IMU
subscriptions, operator reset/arm controls, a real emergency-stop input and
hardware lifecycle integration remain to be wired in ROS and tested in Ubuntu.
The controller currently uses the command checks only. The supervisor's other
monitors are not automatically attached to running ROS controllers.

A stopped decision contains zero position, velocity, effort, kp and kd plus
`disable_requested=true`. Zero gains and feedforward request zero servo torque.
This does not hold the robot standing, remove electrical power or execute a CAN
disable frame. The runtime adapter must route the disable request to the
hardware layer and handle transmission failures. The estimated MIT torque is
a software check, not a measurement of the actuator's actual output torque.

## State transitions

1. Start in `Disarmed`, with zero output.
2. An explicit `arm(inputs, now_ns)` succeeds only with healthy required inputs.
3. `evaluate()` passes the complete command while active and healthy.
4. A detected fault enters `Faulted` and latches its reason and joint index.
5. Emergency stop enters `EmergencyStopped` and takes priority over ordinary
   faults. Releasing the stop alone leaves it latched.
6. `reset()` succeeds only after required inputs become healthy. It returns to
   `Disarmed`. Then a command received strictly after reset plus a new explicit
   `arm()` is required.
7. Explicit disarm also requires a new command before another arm.

Faults never recover merely because the next sample is healthy. Disarm cannot
clear a latched fault. A failed reset leaves the latch intact.

## Input contract

- Joint order is LF, LM, LR, RF, RM, RR, each coxa/femur/tibia.
- Positions are URDF radians, velocities rad/s and efforts N*m.
- IMU quaternion uses x/y/z/w and rotates the robot base into a world frame
  whose Z axis points up. Convert sensor mounting orientation before submission.
- All reception times and `now_ns` come from one nonnegative monotonic clock,
  e.g. `std::chrono::steady_clock`. ROS message header stamps are not reception
  times. A paused simulation needs an explicit watchdog policy in its adapter.
- Update each motor's timestamp only on genuine new feedback. Polling cached
  hardware state does not count as new reception.
- Inputs are coherent snapshots from the runtime adapter. Invoke all methods
  from one owning control thread, or serialize access externally.
- Check `Decision::state`, `violation`, `output` and `disable_requested` each
  control cycle. `arm()`, `reset()` and `disarm()` must come from explicit
  operator/lifecycle actions.
- The core performs no logging, ROS calls, file I/O or dynamic allocation in
  evaluation. Confirm execution time on the target computer before deployment.

`check_command()` can also be used independently with a custom
`JointLimitsArray`. Both the input command and the caller's limits are checked.
Commands are rejected atomically, without clipping individual fields.

## Build and verification

In ROS 2 Humble:

```bash
cd ros2_ws
colcon build --packages-up-to hexapod_controllers
colcon test --packages-select hexapod_safety hexapod_controllers
colcon test-result --verbose
```

Standalone, with CMake and a C++17 compiler:

```bash
cmake -S ros2_ws/src/hexapod_safety -B /tmp/hexapod-safety-build
cmake --build /tmp/hexapod-safety-build
ctest --test-dir /tmp/hexapod-safety-build --output-on-failure
```

Tests inject failures into all 18 joints and exercise command limits, non-finite
values, stale/missing feedback, IMU faults, communication loss, torque estimates,
clock rollback, emergency-stop priority, latch/reset/arm behavior and zero
outputs. A separate check compares the compiled default limits against the
canonical URDF source. The ROS controller tests include out-of-range and
negative-gain rejection cases, to run in the ROS environment.

Link consumers to `hexapod_safety::hexapod_safety` after
`find_package(hexapod_safety REQUIRED)`.
