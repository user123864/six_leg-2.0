#include "hexapod_controllers/motor_command_controller.hpp"

#include <hexapod_interfaces/msg/motor_command.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <set>
#include <string>

namespace {

int check(bool condition, const char * message)
{
  if (condition) {
    return 0;
  }
  std::cerr << "FAILED: " << message << '\n';
  return 1;
}

hexapod_interfaces::msg::MotorCommandArray valid_message()
{
  hexapod_interfaces::msg::MotorCommandArray message;
  const auto & names = hexapod_controllers::canonical_joint_names();
  for (std::size_t reverse = names.size(); reverse > 0; --reverse) {
    const auto index = reverse - 1;
    hexapod_interfaces::msg::MotorCommand command;
    command.joint_name = names[index];
    command.position = 0.01 * static_cast<double>(index) + 0.1;
    command.velocity = static_cast<double>(index) + 0.2;
    command.effort = 0.01 * static_cast<double>(index) + 0.3;
    command.kp = static_cast<double>(index) + 0.4;
    command.kd = 0.01 * static_cast<double>(index) + 0.5;
    message.commands.push_back(command);
  }
  return message;
}

}  // namespace

int main()
{
  int failures = 0;
  std::string error;
  hexapod_controllers::CommandSetpoint setpoint;

  auto message = valid_message();
  failures += check(
    hexapod_controllers::parse_motor_command_array(message, setpoint, error),
    "complete named command must parse");
  failures += check(
    std::abs(setpoint.joints[0].position - 0.1) < 1.0e-12 &&
    std::abs(setpoint.joints[17].kd - 0.67) < 1.0e-12,
    "joint-name parsing must restore canonical order");

  const auto interfaces = hexapod_controllers::required_command_interface_names();
  failures += check(interfaces.size() == 90, "controller must request 90 interfaces");
  failures += check(
    std::set<std::string>(interfaces.begin(), interfaces.end()).size() == 90,
    "controller interface requests must be unique");
  failures += check(
    interfaces.front() == "lf_coxa_joint/position" &&
    interfaces.back() == "rr_tibia_joint/kd",
    "controller interface order must be canonical");

  auto missing = valid_message();
  missing.commands.pop_back();
  failures += check(
    !hexapod_controllers::parse_motor_command_array(missing, setpoint, error),
    "partial command must be rejected");

  auto duplicate = valid_message();
  duplicate.commands[0].joint_name = duplicate.commands[1].joint_name;
  failures += check(
    !hexapod_controllers::parse_motor_command_array(duplicate, setpoint, error),
    "duplicate joint command must be rejected");

  auto non_finite = valid_message();
  non_finite.commands[0].kp = std::numeric_limits<double>::quiet_NaN();
  failures += check(
    !hexapod_controllers::parse_motor_command_array(non_finite, setpoint, error),
    "non-finite command must be rejected");

  auto out_of_range = valid_message();
  out_of_range.commands[0].position = 3.0;
  failures += check(
    !hexapod_controllers::parse_motor_command_array(out_of_range, setpoint, error),
    "out-of-range position must be rejected");
  auto negative_gain = valid_message();
  negative_gain.commands[0].kp = -1.0;
  failures += check(
    !hexapod_controllers::parse_motor_command_array(negative_gain, setpoint, error),
    "negative servo gain must be rejected");

  if (failures == 0) {
    std::cout << "motor_command_controller tests passed\n";
  }
  return failures == 0 ? 0 : 1;
}
