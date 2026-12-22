# hexapod_estimation

The current deliverable is a C++17 gyroscope/IMU interface. Mounting location
and orientation are explicitly left uncalibrated.

## Data boundary

`ImuSample` carries:
- a named sensor frame, default expected name `imu_sensor`;
- angular velocity in rad/s in that sensor frame;
- optional specific force in m/s^2 and optional sensor-to-reference orientation;
- genuine host reception time and optional acquisition time.

Optional fields remain absent when the device does not provide them. A hardware
driver converts vendor units before calling `ImuInterface::submit()`. It also
maps any device clock into the same monotonic host time domain. When acquisition
time is unknown, leave `measured_ns` empty rather than inventing a timestamp.

`submit()` reports invalid vectors/quaternions, wrong frames, invalid times,
duplicates and out-of-order samples. It preserves the last accepted cache on
rejection. The caller handles the returned error explicitly.
`read()` reports cached freshness without refreshing its reception timestamp.
The default timeout is 100 ms. Use one owning thread or serialize access.
A deliberate time-origin change requires `reset()`.

## Undetermined mounting pose

`ImuMount::sensor_to_base` and `position_in_base` are both optional and initially
unset. These values are calibration metadata, independent of the placeholder
`imu_link` in the robot description.

Angular velocity can be received in the sensor frame before mounting is fixed.
After installation orientation is calibrated, `angular_velocity_in_base()`
uses that rotation to express gyro readings in `base_link`. It returns
`MountUncalibrated` until the rotation is supplied. Gyro rotation requires no
translation offset. The mounting position is reserved for future accelerometer
lever-arm compensation.

## Example

```cpp
#include <hexapod_estimation/imu_interface.hpp>

hexapod_estimation::ImuInterface imu;
hexapod_estimation::ImuSample reading;
reading.frame_id = "imu_sensor";
reading.angular_velocity << 0.01, -0.02, 0.03;
reading.received_ns = reception_time_ns;  // host steady clock
const auto accepted = imu.submit(reading, reception_time_ns);
const auto snapshot = imu.read(current_time_ns);

hexapod_estimation::ImuMount mount;  // physical pose awaits calibration
// Fill mount.sensor_to_base and mount.position_in_base after calibration.
```

This package provides the data interface. The H30 serial SDK sources and ROS
adapter are now organized in ../third_party and ../hexapod_estimation_ros. See
../hexapod_estimation_ros/README.md for configuration and bringup. Physical
stream validation and mounting calibration are pending; state fusion and robot
velocity/position estimation remain subsequent work.

## Build

```bash
cmake -S ros2_ws/src/hexapod_estimation -B /tmp/hexapod-imu-build
cmake --build /tmp/hexapod-imu-build
ctest --test-dir /tmp/hexapod-imu-build --output-on-failure
```

In ROS 2, build the same package with colcon. Link callers to
`hexapod_estimation::hexapod_estimation` after finding the package.
