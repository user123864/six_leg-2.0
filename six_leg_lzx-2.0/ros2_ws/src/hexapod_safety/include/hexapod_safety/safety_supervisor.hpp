#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace hexapod_safety {

constexpr std::size_t kJointCount = 18;
constexpr std::size_t kNoJoint = kJointCount;
using TimeNs = std::int64_t;

const std::array<const char *, kJointCount> & joint_names();

struct JointCommand {
  double position = 0.0;
  double velocity = 0.0;
  double effort = 0.0;
  double kp = 0.0;
  double kd = 0.0;
};

struct CommandSet {
  std::array<JointCommand, kJointCount> joints{};
};

struct JointLimits {
  double position_min = 0.0;
  double position_max = 0.0;
  double velocity_max = 20.94;
  double effort_max = 7.0;
  double kp_max = 500.0;
  double kd_max = 5.0;
};
using JointLimitsArray = std::array<JointLimits, kJointCount>;
const JointLimitsArray & default_joint_limits();

enum class Fault {
  None, InvalidConfiguration, InvalidCommand, CommandLimit, CommandTimeout,
  FeedbackTimeout, InvalidFeedback, FeedbackLimit, ImuTimeout, InvalidOrientation,
  ExcessiveTilt, PredictedTorqueLimit, Communication, EmergencyStop, Clock,
  FreshCommandRequired
};
const char * fault_name(Fault fault) noexcept;

struct Violation {
  Fault fault = Fault::None;
  std::size_t joint = kNoJoint;
  bool ok() const noexcept {return fault == Fault::None;}
};

// Whole-frame rejection. The input is never clamped or partially modified.
Violation check_command(
  const CommandSet & command, const JointLimitsArray & limits = default_joint_limits()) noexcept;

struct CommandInput {
  CommandSet value{};
  TimeNs received_ns = 0;
  bool available = false;
};

struct JointFeedback {
  double position = 0.0;
  double velocity = 0.0;
  double effort = 0.0;
  TimeNs received_ns = 0;
  bool available = false;
};

struct ImuInput {
  std::array<double, 4> orientation_xyzw{0.0, 0.0, 0.0, 1.0};
  TimeNs received_ns = 0;
  bool available = false;
};

struct Inputs {
  CommandInput command{};
  std::array<JointFeedback, kJointCount> joints{};
  ImuInput imu{};
  bool communication_ok = true;
  bool emergency_stop = false;
};

struct Config {
  JointLimitsArray limits = default_joint_limits();
  TimeNs command_timeout_ns = 100000000;
  TimeNs feedback_timeout_ns = 100000000;
  TimeNs imu_timeout_ns = 100000000;
  double feedback_position_margin = 0.02;  // radians
  double max_tilt_rad = 0.7853981633974483;  // provisional 45 degrees
  bool require_joint_feedback = true;
  bool require_imu = true;
};

enum class State { Disarmed, Active, Faulted, EmergencyStopped };

struct Decision {
  State state = State::Disarmed;
  Violation violation{};
  CommandSet output{};  // all five fields zero unless active and healthy
  bool disable_requested = true;
};

// Deterministic core, one owner thread. All timestamps use one nonnegative
// monotonic clock. Only genuine reception updates a sample's received_ns.
// Explicit arm/reset/disarm operations must be serialized with evaluate().
class SafetySupervisor {
public:
  explicit SafetySupervisor(Config config = Config{});
  Decision evaluate(const Inputs & inputs, TimeNs now_ns) noexcept;
  bool arm(const Inputs & inputs, TimeNs now_ns) noexcept;
  bool reset(const Inputs & inputs, TimeNs now_ns) noexcept;
  bool disarm(TimeNs now_ns) noexcept;
  State state() const noexcept {return state_;}
  Violation latched_violation() const noexcept {return latched_;}

private:
  Violation inspect(const Inputs & inputs, TimeNs now_ns) const noexcept;
  void latch(Violation violation) noexcept;

  Config config_;
  double min_upright_cosine_ = 0.0;
  State state_ = State::Disarmed;
  Violation latched_{};
  TimeNs last_now_ns_ = -1;
  TimeNs command_after_ns_ = -1;
};

}  // namespace hexapod_safety
