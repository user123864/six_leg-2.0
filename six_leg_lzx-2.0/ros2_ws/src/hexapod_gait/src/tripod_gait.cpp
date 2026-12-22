#include "hexapod_gait/tripod_gait.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace hexapod_gait {
namespace {

double wrap_phase(double phase)
{
  return phase - std::floor(phase);
}

double leg_phase(double phase, std::size_t leg, const Config & config)
{
  return wrap_phase(phase + config.phase_offsets[leg]);
}

// Inverse planar rigid-body motion, so stance feet stay fixed in world when
// the base follows the requested constant twist. z is unchanged.
Eigen::Vector3d stance_position(
  const Eigen::Vector3d & neutral, const Eigen::Vector3d & twist, double time)
{
  const double angle = twist.z() * time;
  const double sine = std::sin(angle);
  const double cosine = std::cos(angle);
  double sinc = 1.0;
  double cosc = 0.0;
  if (angle != 0.0) {
    sinc = sine / angle;
    const double half_sine = std::sin(0.5 * angle);
    cosc = 2.0 * half_sine * half_sine / angle;
  }
  return {
    cosine * neutral.x() + sine * neutral.y() -
    time * (sinc * twist.x() + cosc * twist.y()),
    -sine * neutral.x() + cosine * neutral.y() -
    time * (-cosc * twist.x() + sinc * twist.y()),
    neutral.z()};
}

Eigen::Vector3d stance_velocity(const Eigen::Vector3d & position, const Eigen::Vector3d & twist)
{
  return {-twist.x() + twist.z() * position.y(),
    -twist.y() - twist.z() * position.x(), 0.0};
}

Eigen::Vector3d stance_acceleration(
  const Eigen::Vector3d & position, const Eigen::Vector3d & twist)
{
  const auto velocity = stance_velocity(position, twist);
  return {twist.z() * velocity.y(), -twist.z() * velocity.x(), 0.0};
}

Eigen::Vector3d swing_position(
  const Eigen::Vector3d & neutral, const Eigen::Vector3d & twist,
  double progress, const Config & config)
{
  const double stance_time = config.duty_factor / config.frequency_hz;
  const double swing_time = (1.0 - config.duty_factor) / config.frequency_hz;
  const Eigen::Vector3d start = stance_position(neutral, twist, 0.5 * stance_time);
  const Eigen::Vector3d end = stance_position(neutral, twist, -0.5 * stance_time);
  const Eigen::Vector3d start_velocity = stance_velocity(start, twist) * swing_time;
  const Eigen::Vector3d end_velocity = stance_velocity(end, twist) * swing_time;
  const Eigen::Vector3d start_acceleration =
    stance_acceleration(start, twist) * swing_time * swing_time;
  const Eigen::Vector3d end_acceleration =
    stance_acceleration(end, twist) * swing_time * swing_time;
  const Eigen::Vector3d displacement = end - start;
  const Eigen::Vector3d c2 = 0.5 * start_acceleration;
  const Eigen::Vector3d c3 = 10 * displacement - 6 * start_velocity - 4 * end_velocity -
    1.5 * start_acceleration + 0.5 * end_acceleration;
  const Eigen::Vector3d c4 = -15 * displacement + 8 * start_velocity + 7 * end_velocity +
    1.5 * start_acceleration - end_acceleration;
  const Eigen::Vector3d c5 = 6 * displacement - 3 * start_velocity - 3 * end_velocity -
    0.5 * start_acceleration + 0.5 * end_acceleration;
  Eigen::Vector3d result = start + progress * (start_velocity + progress *
      (c2 + progress * (c3 + progress * (c4 + progress * c5))));
  const double bump = progress * (1.0 - progress);
  result.z() += config.step_height * (64.0 * bump * bump * bump);
  return result;
}

}  // namespace

TripodGait::TripodGait(FootPositions neutral_feet, Config config)
: neutral_(std::move(neutral_feet)), config_(config)
{
  if (!std::isfinite(config.frequency_hz) || config.frequency_hz <= 0.0 ||
    config.frequency_hz > 2.0 ||
    !std::isfinite(1.0 / config.frequency_hz) ||
    !std::isfinite(config.duty_factor) || config.duty_factor < 0.5 ||
    config.duty_factor > 0.9 ||
    !std::isfinite(config.step_height) || config.step_height < 0.0 ||
    !std::isfinite(config.max_stride) || config.max_stride <= 0.0 ||
    !std::isfinite(config.smoothing_time) || config.smoothing_time < 0.01 ||
    !std::isfinite(config.max_update_dt) || config.max_update_dt <= 0.0 ||
    config.max_update_dt > 0.02)
  {
    throw std::invalid_argument("Invalid tripod gait configuration");
  }
  for (const auto & foot : neutral_) {
    if (!foot.allFinite() || !std::isfinite(foot.norm())) {
      throw std::invalid_argument("Neutral feet must be finite base-frame positions");
    }
  }
  for (const double phase : config_.phase_offsets) {
    if (!std::isfinite(phase) || phase < 0. || phase >= 1.) {
      throw std::invalid_argument("Invalid leg phase offset");
    }
  }
  reset();
}

void TripodGait::reset() noexcept
{
  for (auto & stage : filter_) {stage.setZero();}
  phase_ = 0.0;
}

TripodGait::FilterState TripodGait::advance_filter(
  const FilterState & state, const FilterVector & target, double dt) const
{
  const double amount = dt / config_.smoothing_time;
  const double decay = std::exp(-amount);
  const FilterVector first = state[0] - target;
  const FilterVector second = state[1] - target;
  const FilterVector third = state[2] - target;
  return {
    target + decay * first,
    target + decay * (second + amount * first),
    target + decay * (third + amount * second + 0.5 * amount * amount * first)};
}

TripodGait::FilterVector TripodGait::limit_command(
  const VelocityCommand & command, double & scale) const
{
  const Eigen::Vector3d twist(command.forward, command.lateral, command.yaw_rate);
  if (!twist.allFinite()) {throw std::invalid_argument("Velocity command must be finite");}
  double largest_travel = 0.0;
  for (const auto & foot : neutral_) {
    const double travel = std::hypot(
      command.forward - command.yaw_rate * foot.y(),
      command.lateral + command.yaw_rate * foot.x()) *
      config_.duty_factor / config_.frequency_hz;
    if (!std::isfinite(travel)) {throw std::invalid_argument("Velocity command overflow");}
    largest_travel = std::max(largest_travel, travel);
  }
  scale = largest_travel > config_.max_stride ? config_.max_stride / largest_travel : 1.0;
  FilterVector result;
  result.head<3>() = twist * scale;
  result[3] = twist.isZero(0.0) ? 0.0 : 1.0;
  return result;
}

FootPositions TripodGait::positions(double phase, const FilterVector & filtered) const
{
  FootPositions result;
  const Eigen::Vector3d twist = filtered.head<3>();
  const double activation = std::clamp(filtered[3], 0.0, 1.0);
  const double stance_time = config_.duty_factor / config_.frequency_hz;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    const double local_phase = leg_phase(phase, leg, config_);
    Eigen::Vector3d periodic;
    if (local_phase < config_.duty_factor) {
      periodic = stance_position(
        neutral_[leg], twist, (local_phase / config_.duty_factor - 0.5) * stance_time);
    } else {
      periodic = swing_position(
        neutral_[leg], twist,
        (local_phase - config_.duty_factor) / (1.0 - config_.duty_factor), config_);
    }
    result[leg] = neutral_[leg] + activation * (periodic - neutral_[leg]);
  }
  return result;
}

Sample TripodGait::standing() const
{
  Sample result;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {result.feet[leg].position = neutral_[leg];}
  return result;
}

Sample TripodGait::update(double dt, const VelocityCommand & command)
{
  if (!std::isfinite(dt) || dt <= 0.0 || dt > config_.max_update_dt) {
    throw std::invalid_argument("Gait dt must be positive and within max_update_dt");
  }
  double scale = 1.0;
  const auto target = limit_command(command, scale);
  const auto next_filter = advance_filter(filter_, target, dt);
  const double next_phase = wrap_phase(phase_ + config_.frequency_hz * dt);
  if (target[3] == 0.0 && next_filter[2].cwiseAbs().maxCoeff() < 1.0e-10) {
    reset();
    return standing();
  }
  // Central differentiation includes command smoothing and activation dynamics,
  // in addition to the periodic path. It also works across phase wrap because
  // the stance/swing path matches position, velocity and acceleration.
  constexpr double derivative_dt = 1.0e-5;
  const auto current = positions(next_phase, next_filter[2]);
  const auto ahead = positions(
    next_phase + config_.frequency_hz * derivative_dt,
    advance_filter(next_filter, target, derivative_dt)[2]);
  const auto behind = positions(
    next_phase - config_.frequency_hz * derivative_dt,
    advance_filter(next_filter, target, -derivative_dt)[2]);

  Sample result;
  result.filtered_command = {next_filter[2][0], next_filter[2][1], next_filter[2][2]};
  result.activation = std::clamp(next_filter[2][3], 0.0, 1.0);
  result.requested_stride_scale = scale;
  result.state = target[3] > 0.0 &&
    (next_filter[2] - target).cwiseAbs().maxCoeff() < 1.0e-6 ?
    MotionState::Walking : MotionState::Transitioning;
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    auto & foot = result.feet[leg];
    foot.position = current[leg];
    foot.velocity = (ahead[leg] - behind[leg]) / (2.0 * derivative_dt);
    if (!foot.position.allFinite() || !foot.velocity.allFinite()) {
      throw std::invalid_argument("Gait reference overflow");
    }
    foot.phase = leg_phase(next_phase, leg, config_);
    foot.contact = foot.phase < config_.duty_factor;
  }
  filter_ = next_filter;
  phase_ = next_phase;
  return result;
}

Sample TripodGait::single_leg_lift(std::size_t leg, double elapsed, double duration) const
{
  if (leg >= kLegCount || !std::isfinite(elapsed) || !std::isfinite(duration) || duration <= 0.0) {
    throw std::invalid_argument("Invalid single-leg lift arguments");
  }
  auto result = standing();
  if (elapsed <= 0.0 || elapsed >= duration) {return result;}
  const double u = elapsed / duration;
  const double bump = u * (1.0 - u);
  auto & foot = result.feet[leg];
  foot.position.z() += config_.step_height * (64.0 * bump * bump * bump);
  foot.velocity.z() = config_.step_height * (192.0 * bump * bump * (1.0 - 2.0 * u)) / duration;
  if (!foot.position.allFinite() || !foot.velocity.allFinite()) {
    throw std::invalid_argument("Single-leg reference overflow");
  }
  foot.contact = false;
  foot.phase = u;
  result.state = MotionState::Transitioning;
  result.activation = 1.0;
  return result;
}

}  // namespace hexapod_gait
