#pragma once

#include <Eigen/Core>

#include <array>
#include <cstddef>

namespace hexapod_gait {

constexpr std::size_t kLegCount = 6;
using FootPositions = std::array<Eigen::Vector3d, kLegCount>;

struct VelocityCommand {
  double forward = 0.0;  // m/s in base_link
  double lateral = 0.0;  // m/s, positive left
  double yaw_rate = 0.0;  // rad/s, positive counterclockwise
};

struct Config {
  double frequency_hz = 0.5;
  double duty_factor = 0.65;
  double step_height = 0.01;  // metres
  double max_stride = 0.04;  // metres, stance travel along its arc
  double smoothing_time = 0.12;  // time constant of each of three cascaded filters
  double max_update_dt = 0.02;
  std::array<double, kLegCount> phase_offsets{{0., .5, 0., .5, 0., .5}};
};

struct FootReference {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  bool contact = true;  // planned contact, not a contact measurement
  double phase = 0.0;  // [0,1), stance first
};

enum class MotionState { Standing, Transitioning, Walking };

struct Sample {
  std::array<FootReference, kLegCount> feet{};
  VelocityCommand filtered_command{};
  MotionState state = MotionState::Standing;
  double activation = 0.0;
  double requested_stride_scale = 1.0;
};

// Neutral feet are actual FK positions in base_link, in LF, LM, LR, RF, RM, RR
// order. One instance per owning control thread. Frequency/duty/geometry remain
// fixed for an instance. Runtime commands use update(), with a bounded dt.
class TripodGait {
public:
  explicit TripodGait(FootPositions neutral_feet, Config config = Config{});
  Sample update(double dt, const VelocityCommand & command);
  Sample standing() const;
  Sample single_leg_lift(std::size_t leg, double elapsed, double duration) const;
  void reset() noexcept;
  const Config & config() const noexcept {return config_;}

private:
  using FilterVector = Eigen::Matrix<double, 4, 1>;
  using FilterState = std::array<FilterVector, 3>;
  FilterState advance_filter(const FilterState & state, const FilterVector & target, double dt) const;
  FootPositions positions(double phase, const FilterVector & filtered) const;
  FilterVector limit_command(const VelocityCommand & command, double & scale) const;

  FootPositions neutral_;
  Config config_;
  FilterState filter_;
  double phase_ = 0.0;
};

}  // namespace hexapod_gait
