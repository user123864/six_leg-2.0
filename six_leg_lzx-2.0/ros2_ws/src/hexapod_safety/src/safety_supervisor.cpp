#include "hexapod_safety/safety_supervisor.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace hexapod_safety {
namespace {

bool valid_limits(const JointLimits & limit) noexcept
{
  return std::isfinite(limit.position_min) && std::isfinite(limit.position_max) &&
         limit.position_min < limit.position_max &&
         std::isfinite(limit.velocity_max) && limit.velocity_max > 0.0 &&
         std::isfinite(limit.effort_max) && limit.effort_max > 0.0 &&
         std::isfinite(limit.kp_max) && limit.kp_max >= 0.0 &&
         std::isfinite(limit.kd_max) && limit.kd_max >= 0.0;
}

bool finite_command(const JointCommand & command) noexcept
{
  return std::isfinite(command.position) && std::isfinite(command.velocity) &&
         std::isfinite(command.effort) && std::isfinite(command.kp) &&
         std::isfinite(command.kd);
}

Violation sample_age(
  bool available, TimeNs received, TimeNs now, TimeNs timeout, Fault stale,
  std::size_t joint = kNoJoint) noexcept
{
  if (!available) {return {stale, joint};}
  if (received < 0 || received > now) {return {Fault::Clock, joint};}
  if (now - received > timeout) {return {stale, joint};}
  return {};
}

}  // namespace

const std::array<const char *, kJointCount> & joint_names()
{
  static const std::array<const char *, kJointCount> names{
    "lf_coxa_joint", "lf_femur_joint", "lf_tibia_joint",
    "lm_coxa_joint", "lm_femur_joint", "lm_tibia_joint",
    "lr_coxa_joint", "lr_femur_joint", "lr_tibia_joint",
    "rf_coxa_joint", "rf_femur_joint", "rf_tibia_joint",
    "rm_coxa_joint", "rm_femur_joint", "rm_tibia_joint",
    "rr_coxa_joint", "rr_femur_joint", "rr_tibia_joint"};
  return names;
}

const JointLimitsArray & default_joint_limits()
{
  static const JointLimitsArray limits = [] {
      JointLimitsArray result{};
      constexpr double position_max[3]{1.0472, 1.5708, 2.3562};
      for (std::size_t i = 0; i < kJointCount; ++i) {
        result[i].position_min = -position_max[i % 3];
        result[i].position_max = position_max[i % 3];
      }
      return result;
    }();
  return limits;
}

const char * fault_name(Fault fault) noexcept
{
  switch (fault) {
    case Fault::None: return "none";
    case Fault::InvalidConfiguration: return "invalid_configuration";
    case Fault::InvalidCommand: return "invalid_command";
    case Fault::CommandLimit: return "command_limit";
    case Fault::CommandTimeout: return "command_timeout";
    case Fault::FeedbackTimeout: return "feedback_timeout";
    case Fault::InvalidFeedback: return "invalid_feedback";
    case Fault::FeedbackLimit: return "feedback_limit";
    case Fault::ImuTimeout: return "imu_timeout";
    case Fault::InvalidOrientation: return "invalid_orientation";
    case Fault::ExcessiveTilt: return "excessive_tilt";
    case Fault::PredictedTorqueLimit: return "predicted_torque_limit";
    case Fault::Communication: return "communication";
    case Fault::EmergencyStop: return "emergency_stop";
    case Fault::Clock: return "clock";
    case Fault::FreshCommandRequired: return "fresh_command_required";
  }
  return "unknown";
}

Violation check_command(const CommandSet & command, const JointLimitsArray & limits) noexcept
{
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const auto & value = command.joints[i];
    const auto & limit = limits[i];
    if (!valid_limits(limit)) {return {Fault::InvalidConfiguration, i};}
    if (!finite_command(value)) {return {Fault::InvalidCommand, i};}
    if (value.position < limit.position_min || value.position > limit.position_max ||
      std::abs(value.velocity) > limit.velocity_max ||
      std::abs(value.effort) > limit.effort_max ||
      value.kp < 0.0 || value.kp > limit.kp_max || value.kd < 0.0 || value.kd > limit.kd_max)
    {
      return {Fault::CommandLimit, i};
    }
  }
  return {};
}

SafetySupervisor::SafetySupervisor(Config config)
: config_(std::move(config))
{
  if (config_.command_timeout_ns <= 0 || config_.feedback_timeout_ns <= 0 ||
    config_.imu_timeout_ns <= 0 ||
    !std::isfinite(config_.feedback_position_margin) || config_.feedback_position_margin < 0.0 ||
    !std::isfinite(config_.max_tilt_rad) || config_.max_tilt_rad <= 0.0 ||
    config_.max_tilt_rad >= 3.14159265358979323846)
  {
    throw std::invalid_argument("Invalid safety thresholds");
  }
  for (const auto & limit : config_.limits) {
    if (!valid_limits(limit)) {throw std::invalid_argument("Invalid safety joint limits");}
  }
  min_upright_cosine_ = std::cos(config_.max_tilt_rad);
}

Violation SafetySupervisor::inspect(const Inputs & inputs, TimeNs now) const noexcept
{
  if (inputs.emergency_stop) {return {Fault::EmergencyStop};}
  if (now < 0 || now < last_now_ns_) {return {Fault::Clock};}
  if (!inputs.communication_ok) {return {Fault::Communication};}
  auto violation = sample_age(
    inputs.command.available, inputs.command.received_ns, now,
    config_.command_timeout_ns, Fault::CommandTimeout);
  if (!violation.ok()) {return violation;}
  violation = check_command(inputs.command.value, config_.limits);
  if (!violation.ok()) {return violation;}

  if (config_.require_joint_feedback) {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto & feedback = inputs.joints[i];
      const auto & limit = config_.limits[i];
      violation = sample_age(
        feedback.available, feedback.received_ns, now, config_.feedback_timeout_ns,
        Fault::FeedbackTimeout, i);
      if (!violation.ok()) {return violation;}
      if (!std::isfinite(feedback.position) || !std::isfinite(feedback.velocity) ||
        !std::isfinite(feedback.effort))
      {
        return {Fault::InvalidFeedback, i};
      }
      if (feedback.position < limit.position_min - config_.feedback_position_margin ||
        feedback.position > limit.position_max + config_.feedback_position_margin ||
        std::abs(feedback.velocity) > limit.velocity_max ||
        std::abs(feedback.effort) > limit.effort_max)
      {
        return {Fault::FeedbackLimit, i};
      }
      const auto & command = inputs.command.value.joints[i];
      const double torque = command.kp * (command.position - feedback.position) +
        command.kd * (command.velocity - feedback.velocity) + command.effort;
      if (!std::isfinite(torque) || std::abs(torque) > limit.effort_max) {
        return {Fault::PredictedTorqueLimit, i};
      }
    }
  }

  if (config_.require_imu) {
    violation = sample_age(
      inputs.imu.available, inputs.imu.received_ns, now, config_.imu_timeout_ns, Fault::ImuTimeout);
    if (!violation.ok()) {return violation;}
    const auto & q = inputs.imu.orientation_xyzw;
    double squared_norm = 0.0;
    for (const double value : q) {
      if (!std::isfinite(value)) {return {Fault::InvalidOrientation};}
      squared_norm += value * value;
    }
    if (!std::isfinite(squared_norm) || std::abs(squared_norm - 1.0) > 1.0e-3) {
      return {Fault::InvalidOrientation};
    }
    const double upright_cosine = 1.0 - 2.0 * (q[0] * q[0] + q[1] * q[1]) / squared_norm;
    if (upright_cosine < min_upright_cosine_) {return {Fault::ExcessiveTilt};}
  }
  return {};
}

void SafetySupervisor::latch(Violation violation) noexcept
{
  latched_ = violation;
  state_ = violation.fault == Fault::EmergencyStop ? State::EmergencyStopped : State::Faulted;
}

Decision SafetySupervisor::evaluate(const Inputs & inputs, TimeNs now) noexcept
{
  auto violation = inspect(inputs, now);
  if (now >= 0 && now >= last_now_ns_) {last_now_ns_ = now;}
  if (inputs.emergency_stop) {
    latch({Fault::EmergencyStop});
  } else if (state_ == State::Active && !violation.ok()) {
    latch(violation);
  }

  Decision result;
  result.state = state_;
  if (state_ == State::Faulted || state_ == State::EmergencyStopped) {
    result.violation = latched_;
    return result;
  }
  if (state_ == State::Disarmed && violation.ok() &&
    inputs.command.received_ns <= command_after_ns_)
  {
    violation = {Fault::FreshCommandRequired};
  }
  result.violation = violation;
  if (state_ == State::Active) {
    result.output = inputs.command.value;
    result.disable_requested = false;
  }
  return result;
}

bool SafetySupervisor::arm(const Inputs & inputs, TimeNs now) noexcept
{
  const auto decision = evaluate(inputs, now);
  if (state_ != State::Disarmed || !decision.violation.ok()) {return false;}
  state_ = State::Active;
  return true;
}

bool SafetySupervisor::reset(const Inputs & inputs, TimeNs now) noexcept
{
  if (state_ == State::Active || !inspect(inputs, now).ok()) {return false;}
  state_ = State::Disarmed;
  latched_ = {};
  command_after_ns_ = now;
  last_now_ns_ = now;
  return true;
}

bool SafetySupervisor::disarm(TimeNs now) noexcept
{
  if (state_ == State::Faulted || state_ == State::EmergencyStopped) {return false;}
  if (now < 0 || now < last_now_ns_) {
    latch({Fault::Clock});
    return false;
  }
  state_ = State::Disarmed;
  last_now_ns_ = now;
  command_after_ns_ = now;
  return true;
}

}  // namespace hexapod_safety
