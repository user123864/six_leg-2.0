#include "hexapod_safety/safety_supervisor.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace hexapod_safety;
namespace {
int checks = 0;

void require(bool condition, const char * message)
{
  ++checks;
  if (!condition) {throw std::runtime_error(message);}
}

Inputs healthy(TimeNs now)
{
  Inputs input;
  input.command.available = true;
  input.command.received_ns = now;
  input.imu.available = true;
  input.imu.received_ns = now;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    input.joints[i].available = true;
    input.joints[i].received_ns = now;
    input.command.value.joints[i] = {0.05, 0.0, 0.0, 20.0, 0.5};
  }
  return input;
}

void stopped(const Decision & decision, Fault fault)
{
  require(decision.disable_requested, "stop must request disable");
  require(decision.violation.fault == fault, "unexpected stop reason");
  for (const auto & command : decision.output.joints) {
    require(command.position == 0.0 && command.velocity == 0.0 &&
      command.effort == 0.0 && command.kp == 0.0 && command.kd == 0.0,
      "stop leaked a nonzero command field");
  }
}

void test_command_limits()
{
  CommandSet input;
  const auto & limits = default_joint_limits();
  require(check_command(input).ok(), "zero command must be valid");
  double JointCommand::* fields[]{
    &JointCommand::position, &JointCommand::velocity, &JointCommand::effort,
    &JointCommand::kp, &JointCommand::kd};
  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    for (const auto field : fields) {
      for (const double invalid : {
          std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::infinity(),
          -std::numeric_limits<double>::infinity()})
      {
        auto bad = input;
        bad.joints[joint].*field = invalid;
        const auto result = check_command(bad);
        require(result.fault == Fault::InvalidCommand && result.joint == joint,
          "non-finite command or joint index missed");
      }
    }
    auto boundary = input;
    boundary.joints[joint] = {
      limits[joint].position_max, limits[joint].velocity_max, limits[joint].effort_max,
      limits[joint].kp_max, limits[joint].kd_max};
    require(check_command(boundary).ok(), "inclusive upper boundaries rejected");
    boundary.joints[joint] = {
      limits[joint].position_min, -limits[joint].velocity_max, -limits[joint].effort_max, 0, 0};
    require(check_command(boundary).ok(), "inclusive lower boundaries rejected");
    const double invalid_values[]{
      limits[joint].position_max + 0.001, limits[joint].velocity_max + 0.001,
      limits[joint].effort_max + 0.001, limits[joint].kp_max + 0.001,
      limits[joint].kd_max + 0.001};
    for (std::size_t field = 0; field < 5; ++field) {
      auto bad = input;
      bad.joints[joint].*fields[field] = invalid_values[field];
      const auto result = check_command(bad);
      require(result.fault == Fault::CommandLimit && result.joint == joint,
        "upper command limit missed");
      bad.joints[joint].*fields[field] = -invalid_values[field];
      require(check_command(bad).fault == Fault::CommandLimit, "lower command limit missed");
    }
  }
  auto invalid_limits = limits;
  invalid_limits[4].position_max = invalid_limits[4].position_min;
  require(check_command(input, invalid_limits).fault == Fault::InvalidConfiguration,
    "invalid limits accepted");
}

void test_lifecycle()
{
  const TimeNs now = 1000000000;
  auto input = healthy(now);
  SafetySupervisor safety;
  const auto initial = safety.evaluate(input, now);
  require(initial.state == State::Disarmed, "supervisor must start disarmed");
  stopped(initial, Fault::None);
  require(safety.arm(input, now), "healthy inputs must arm");
  auto active = safety.evaluate(input, now);
  require(active.state == State::Active && !active.disable_requested, "arm did not activate");
  require(active.output.joints[17].position == 0.05, "healthy command not passed through");
  require(!safety.reset(input, now), "active state must not reset");
  input.command.value.joints[7].kp = -1;
  auto faulted = safety.evaluate(input, now);
  stopped(faulted, Fault::CommandLimit);
  require(faulted.violation.joint == 7, "fault joint index missing");
  require(safety.state() == State::Faulted, "fault must latch");
  input = healthy(now + 1);
  stopped(safety.evaluate(input, now + 1), Fault::CommandLimit);
  require(!safety.arm(input, now + 1), "healthy data must not bypass fault latch");
  require(!safety.disarm(now + 1), "disarm must not clear a fault");
  require(safety.reset(input, now + 1), "healthy explicit reset failed");
  stopped(safety.evaluate(input, now + 1), Fault::FreshCommandRequired);
  require(!safety.arm(input, now + 1), "pre-reset command must not rearm");
  input = healthy(now + 2);
  require(safety.arm(input, now + 2), "new post-reset command did not rearm");
  require(safety.disarm(now + 2), "active disarm failed");
  require(!safety.arm(input, now + 2), "disarm must require a new command");
}

void test_watchdogs_and_feedback()
{
  const TimeNs now = 1000000000;
  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    for (int fault = 0; fault < 6; ++fault) {
      SafetySupervisor safety;
      auto input = healthy(now);
      require(safety.arm(input, now), "setup arm failed");
      Fault expected = Fault::FeedbackTimeout;
      if (fault == 0) {input.joints[joint].available = false;}
      if (fault == 1) {input.joints[joint].received_ns = now - 100000001;}
      if (fault == 2) {
        input.joints[joint].position = std::numeric_limits<double>::quiet_NaN();
        expected = Fault::InvalidFeedback;
      }
      if (fault == 3) {
        input.joints[joint].position = default_joint_limits()[joint].position_max + 0.021;
        expected = Fault::FeedbackLimit;
      }
      if (fault == 4) {
        input.joints[joint].velocity = 21.0;
        expected = Fault::FeedbackLimit;
      }
      if (fault == 5) {
        input.joints[joint].effort = -7.1;
        expected = Fault::FeedbackLimit;
      }
      const auto result = safety.evaluate(input, now);
      stopped(result, expected);
      require(result.violation.joint == joint, "per-joint feedback watchdog lost its index");
      require(!safety.reset(input, now), "persistent feedback fault must block reset");
    }
  }

  SafetySupervisor safety;
  auto input = healthy(0);
  require(safety.arm(input, 0), "timestamp zero must be a valid reception");
  require(safety.evaluate(input, 100000000).state == State::Active,
    "exact timeout boundary should remain valid");
  stopped(safety.evaluate(input, 100000001), Fault::CommandTimeout);

  SafetySupervisor future;
  input = healthy(now);
  require(future.arm(input, now), "setup arm failed");
  input.joints[9].received_ns = now + 1;
  stopped(future.evaluate(input, now), Fault::Clock);

  SafetySupervisor long_uptime;
  input = healthy(std::numeric_limits<TimeNs>::max());
  require(long_uptime.arm(input, std::numeric_limits<TimeNs>::max()),
    "large valid monotonic timestamps were rejected");
  stopped(long_uptime.evaluate(input, 0), Fault::Clock);
}

void test_orientation_and_estop()
{
  const TimeNs now = 1000000000;
  const Fault expected[]{
    Fault::ImuTimeout, Fault::InvalidOrientation, Fault::ExcessiveTilt,
    Fault::Communication, Fault::PredictedTorqueLimit, Fault::Clock};
  for (int kind = 0; kind < 6; ++kind) {
    SafetySupervisor safety;
    auto input = healthy(now);
    require(safety.arm(input, now), "setup arm failed");
    if (kind == 0) {input.imu.received_ns = now - 100000001;}
    if (kind == 1) {input.imu.orientation_xyzw = {0, 0, 0, 0};}
    if (kind == 2) {input.imu.orientation_xyzw = {0.5, 0, 0, std::sqrt(0.75)};}
    if (kind == 3) {input.communication_ok = false;}
    if (kind == 4) {input.command.value.joints[3].kp = 500;}
    const auto result = safety.evaluate(input, kind == 5 ? now - 1 : now);
    stopped(result, expected[kind]);
    input.emergency_stop = true;
    const auto emergency = safety.evaluate(input, now);
    stopped(emergency, Fault::EmergencyStop);
    require(emergency.state == State::EmergencyStopped, "emergency must override ordinary fault");
    require(!safety.reset(input, now), "held emergency stop must block reset");
    input = healthy(now + 1);
    stopped(safety.evaluate(input, now + 1), Fault::EmergencyStop);
    require(safety.reset(input, now + 1), "released stop and healthy data must permit reset");
  }
  SafetySupervisor yaw;
  auto input = healthy(now);
  input.imu.orientation_xyzw = {0, 0, 1, 0};
  require(yaw.arm(input, now), "yaw must not trigger tilt");
  SafetySupervisor startup;
  input.emergency_stop = true;
  require(!startup.arm(input, now), "startup emergency stop must block arming");
  require(startup.state() == State::EmergencyStopped, "startup emergency was not latched");

  SafetySupervisor missing;
  require(!missing.arm(Inputs{}, now), "missing data must block arming");
  require(missing.state() == State::Disarmed, "startup missing data should wait disarmed");
}

void test_configuration()
{
  Config config;
  config.command_timeout_ns = 0;
  bool rejected = false;
  try {SafetySupervisor invalid(config);} catch (const std::invalid_argument &) {rejected = true;}
  require(rejected, "invalid timeout configuration accepted");
  Config command_only;
  command_only.require_joint_feedback = false;
  command_only.require_imu = false;
  SafetySupervisor safety(command_only);
  Inputs input;
  input.command.available = true;
  require(safety.arm(input, 0), "explicit command-only configuration failed");
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc == 2 && std::string(argv[1]) == "--limits") {
    std::cout << '[';
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (i > 0) {std::cout << ',';}
      const auto & limit = default_joint_limits()[i];
      std::cout << "[\"" << joint_names()[i] << "\"," << limit.position_min << ','
                << limit.position_max << ',' << limit.velocity_max << ',' << limit.effort_max << ']';
    }
    std::cout << "]\n";
    return 0;
  }
  try {
    test_command_limits();
    test_lifecycle();
    test_watchdogs_and_feedback();
    test_orientation_and_estop();
    test_configuration();
    std::cout << "Safety supervisor passed " << checks << " checks\n";
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
