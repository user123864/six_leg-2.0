#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstdint>
#include <optional>
#include <string>

namespace hexapod_estimation {

using TimeNs = std::int64_t;

// Raw data in the named sensor frame. Driver adapters convert vendor units to
// rad/s and m/s^2. A supplied quaternion maps sensor frame to its world/reference.
// All supplied timestamps must use one host monotonic time domain.
struct ImuSample {
  std::string frame_id;
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
  std::optional<Eigen::Vector3d> specific_force;
  std::optional<Eigen::Quaterniond> orientation;
  std::optional<TimeNs> measured_ns;  // absent when acquisition time is unknown
  TimeNs received_ns = 0;  // genuine reception time, not a polling timestamp
};

// Unset values explicitly mean "not calibrated". No mounting position or
// rotation is inferred from the current URDF placeholder.
struct ImuMount {
  std::optional<Eigen::Quaterniond> sensor_to_base;
  std::optional<Eigen::Vector3d> position_in_base;
};

enum class ImuStatus {
  Ready, NoData, Stale, ClockError, InvalidFrame, InvalidAngularVelocity,
  InvalidSpecificForce, InvalidOrientation, Duplicate, OutOfOrder,
  MountUncalibrated, InvalidMount
};
const char * imu_status_name(ImuStatus status) noexcept;

struct ImuSnapshot {
  ImuStatus status = ImuStatus::NoData;
  std::optional<ImuSample> sample;
};

struct GyroInBase {
  ImuStatus status = ImuStatus::MountUncalibrated;
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
};

// Converts angular velocity using mounting rotation only. Position is metadata
// for future accelerometer lever-arm compensation and is unnecessary for gyro.
GyroInBase angular_velocity_in_base(const ImuSample & sample, const ImuMount & mount);

struct ImuConfig {
  std::string sensor_frame = "imu_sensor";
  TimeNs timeout_ns = 100000000;
};

// Driver-independent, single-owner data boundary. submit() validates a newly
// received sample. Rejected samples leave the last accepted cache untouched.
// read() returns cache freshness without updating sensor reception timestamps.
// The caller handles submit errors explicitly. This class performs no I/O.
class ImuInterface {
public:
  explicit ImuInterface(ImuConfig config = ImuConfig{});
  ImuStatus submit(const ImuSample & sample, TimeNs now_ns);
  ImuSnapshot read(TimeNs now_ns);
  void reset() noexcept;

private:
  bool accept_clock(TimeNs now_ns) noexcept;
  ImuConfig config_;
  std::optional<ImuSample> sample_;
  TimeNs last_now_ = -1;
};

}  // namespace hexapod_estimation
