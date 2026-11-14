#include <hexapod_estimation/imu_interface.hpp>

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace hexapod_estimation;
namespace {
int checks = 0;
void require(bool value, const char * message)
{
  ++checks;
  if (!value) {throw std::runtime_error(message);}
}

ImuSample sample(TimeNs time)
{
  ImuSample input;
  input.frame_id = "imu_sensor";
  input.angular_velocity << 0.1, -0.2, 0.3;
  input.received_ns = time;
  return input;
}

void test_cache_and_timing()
{
  ImuInterface imu;
  require(imu.read(0).status == ImuStatus::NoData, "uninitialized data was ready");
  auto input = sample(0);
  require(imu.submit(input, 0) == ImuStatus::Ready, "gyro-only sample not accepted");
  auto output = imu.read(100000000);
  require(output.status == ImuStatus::Ready && !output.sample->measured_ns &&
    !output.sample->specific_force && !output.sample->orientation,
    "optional sensor fields were fabricated");
  output = imu.read(100000001);
  require(output.status == ImuStatus::Stale && output.sample->received_ns == 0,
    "polling refreshed reception time");
  require(imu.read(1).status == ImuStatus::ClockError, "clock rollback accepted");
  imu.reset();
  input = sample(5000000);
  input.measured_ns = 1000000;
  require(imu.submit(input, 5000000) == ImuStatus::Ready, "delayed valid sample rejected");
  input.received_ns = 6000000;
  require(imu.submit(input, 6000000) == ImuStatus::Duplicate, "duplicate acquisition accepted");
  require(imu.read(6000000).sample->received_ns == 5000000, "duplicate refreshed cache timestamp");
  input.measured_ns = 0;
  require(imu.submit(input, 6000000) == ImuStatus::OutOfOrder, "older acquisition accepted");
  input.measured_ns = 6000000;
  require(imu.submit(input, 6000000) == ImuStatus::Ready, "new acquisition rejected");
  input.received_ns = 7000000;
  input.measured_ns = 8000000;
  require(imu.submit(input, 7000000) == ImuStatus::ClockError, "future acquisition accepted");
  input = sample(107000001);
  input.measured_ns = 6000000;
  require(imu.submit(input, 107000001) == ImuStatus::Stale,
    "recent reception hid stale acquisition");
  imu.reset();
  input = sample(std::numeric_limits<TimeNs>::max());
  require(imu.submit(input, std::numeric_limits<TimeNs>::max()) == ImuStatus::Ready,
    "large monotonic timestamp overflowed");
}

void test_invalid_samples()
{
  ImuInterface imu;
  const auto good = sample(0);
  require(imu.submit(good, 0) == ImuStatus::Ready, "setup failed");
  auto bad = sample(1);
  bad.frame_id = "wrong_frame";
  require(imu.submit(bad, 1) == ImuStatus::InvalidFrame, "wrong frame accepted");
  bad = sample(1);
  bad.angular_velocity.x() = std::numeric_limits<double>::quiet_NaN();
  require(imu.submit(bad, 1) == ImuStatus::InvalidAngularVelocity, "NaN gyro accepted");
  bad = sample(1);
  bad.specific_force = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
  require(imu.submit(bad, 1) == ImuStatus::InvalidSpecificForce, "invalid acceleration accepted");
  bad = sample(1);
  bad.orientation = Eigen::Quaterniond(0, 0, 0, 0);
  require(imu.submit(bad, 1) == ImuStatus::InvalidOrientation, "zero quaternion accepted");
  require(imu.read(1).sample->received_ns == 0 &&
    (imu.read(1).sample->angular_velocity - good.angular_velocity).norm() == 0,
    "rejected data partially overwrote valid cache");
  auto complete = sample(2);
  complete.specific_force = Eigen::Vector3d(0, 0, 9.81);
  complete.orientation = Eigen::Quaterniond::Identity();
  complete.measured_ns = 2;
  require(imu.submit(complete, 2) == ImuStatus::Ready, "valid optional IMU fields rejected");
  bad = sample(-1);
  require(imu.submit(bad, 2) == ImuStatus::ClockError, "negative reception time accepted");
}

void test_undetermined_mount()
{
  const auto input = sample(0);
  ImuMount mount;
  require(!mount.sensor_to_base && !mount.position_in_base, "mount pose was assumed");
  require(angular_velocity_in_base(input, mount).status == ImuStatus::MountUncalibrated,
    "uncalibrated gyro was treated as base-frame data");
  mount.sensor_to_base = Eigen::Quaterniond(Eigen::AngleAxisd(
      1.5707963267948966, Eigen::Vector3d::UnitZ()));
  const auto transformed = angular_velocity_in_base(input, mount);
  require(transformed.status == ImuStatus::Ready &&
    (transformed.angular_velocity - Eigen::Vector3d(0.2, 0.1, 0.3)).norm() < 1e-12,
    "gyro mounting rotation is incorrect");
  require(!mount.position_in_base, "gyro conversion required a mounting position");
  mount.sensor_to_base = Eigen::Quaterniond(0, 0, 0, 0);
  require(angular_velocity_in_base(input, mount).status == ImuStatus::InvalidMount,
    "invalid calibration quaternion accepted");
}

}  // namespace

int main()
{
  try {
    test_cache_and_timing();
    test_invalid_samples();
    test_undetermined_mount();
    std::cout << "IMU interface passed " << checks << " checks\n";
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
