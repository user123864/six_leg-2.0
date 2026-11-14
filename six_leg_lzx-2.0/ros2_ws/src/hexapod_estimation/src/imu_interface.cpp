#include "hexapod_estimation/imu_interface.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace hexapod_estimation {
namespace {

bool valid_quaternion(const Eigen::Quaterniond & value)
{
  return value.coeffs().allFinite() && std::isfinite(value.norm()) &&
         std::abs(value.norm() - 1.0) <= 1.0e-3;
}

bool expired(const ImuSample & sample, TimeNs now, TimeNs timeout)
{
  return now - sample.received_ns > timeout ||
         (sample.measured_ns && now - *sample.measured_ns > timeout);
}

}  // namespace

const char * imu_status_name(ImuStatus status) noexcept
{
  switch (status) {
    case ImuStatus::Ready: return "ready";
    case ImuStatus::NoData: return "no_data";
    case ImuStatus::Stale: return "stale";
    case ImuStatus::ClockError: return "clock_error";
    case ImuStatus::InvalidFrame: return "invalid_frame";
    case ImuStatus::InvalidAngularVelocity: return "invalid_angular_velocity";
    case ImuStatus::InvalidSpecificForce: return "invalid_specific_force";
    case ImuStatus::InvalidOrientation: return "invalid_orientation";
    case ImuStatus::Duplicate: return "duplicate";
    case ImuStatus::OutOfOrder: return "out_of_order";
    case ImuStatus::MountUncalibrated: return "mount_uncalibrated";
    case ImuStatus::InvalidMount: return "invalid_mount";
  }
  return "unknown";
}

GyroInBase angular_velocity_in_base(const ImuSample & sample, const ImuMount & mount)
{
  if (!sample.angular_velocity.allFinite()) {
    return {ImuStatus::InvalidAngularVelocity, Eigen::Vector3d::Zero()};
  }
  if (!mount.sensor_to_base) {return {};}
  if (!valid_quaternion(*mount.sensor_to_base)) {
    return {ImuStatus::InvalidMount, Eigen::Vector3d::Zero()};
  }
  const Eigen::Vector3d value = mount.sensor_to_base->normalized() * sample.angular_velocity;
  if (!value.allFinite()) {
    return {ImuStatus::InvalidAngularVelocity, Eigen::Vector3d::Zero()};
  }
  return {ImuStatus::Ready, value};
}

ImuInterface::ImuInterface(ImuConfig config)
: config_(std::move(config))
{
  if (config_.sensor_frame.empty() || config_.timeout_ns <= 0) {
    throw std::invalid_argument("IMU frame must be named and timeout must be positive");
  }
}

void ImuInterface::reset() noexcept
{
  sample_.reset();
  last_now_ = -1;
}

bool ImuInterface::accept_clock(TimeNs now) noexcept
{
  if (now < 0 || now < last_now_) {return false;}
  last_now_ = now;
  return true;
}

ImuStatus ImuInterface::submit(const ImuSample & sample, TimeNs now)
{
  if (!accept_clock(now)) {return ImuStatus::ClockError;}
  if (sample.frame_id != config_.sensor_frame) {return ImuStatus::InvalidFrame;}
  if (sample.received_ns < 0 || sample.received_ns > now ||
    (sample.measured_ns && (*sample.measured_ns < 0 || *sample.measured_ns > sample.received_ns)))
  {
    return ImuStatus::ClockError;
  }
  if (!sample.angular_velocity.allFinite()) {return ImuStatus::InvalidAngularVelocity;}
  if (sample.specific_force && !sample.specific_force->allFinite()) {
    return ImuStatus::InvalidSpecificForce;
  }
  if (sample.orientation && !valid_quaternion(*sample.orientation)) {
    return ImuStatus::InvalidOrientation;
  }
  if (expired(sample, now, config_.timeout_ns)) {return ImuStatus::Stale;}
  if (sample_) {
    if (sample.received_ns < sample_->received_ns) {return ImuStatus::OutOfOrder;}
    if (sample.measured_ns && sample_->measured_ns) {
      if (*sample.measured_ns < *sample_->measured_ns) {return ImuStatus::OutOfOrder;}
      if (*sample.measured_ns == *sample_->measured_ns) {return ImuStatus::Duplicate;}
    } else if (sample.received_ns == sample_->received_ns) {
      return ImuStatus::Duplicate;
    }
  }
  sample_ = sample;
  return ImuStatus::Ready;
}

ImuSnapshot ImuInterface::read(TimeNs now)
{
  if (!accept_clock(now)) {return {ImuStatus::ClockError, sample_};}
  if (!sample_) {return {};}
  return {expired(*sample_, now, config_.timeout_ns) ? ImuStatus::Stale : ImuStatus::Ready, sample_};
}

}  // namespace hexapod_estimation
