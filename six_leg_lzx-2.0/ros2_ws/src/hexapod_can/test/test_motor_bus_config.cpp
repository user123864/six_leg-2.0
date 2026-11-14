#include "hexapod_can/motor_bus_config.h"

#include <cmath>
#include <iostream>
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

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "Usage: test_motor_bus_config MOTORS_YAML\n";
    return 2;
  }

  std::string error;
  const auto config = hexapod_can::MotorBusConfig::load_yaml(argv[1], &error);
  if (!config) {
    std::cerr << error << '\n';
    return 1;
  }

  int failures = 0;
  failures += check(config->motors().size() == 18, "configuration must contain 18 motors");
  failures += check(
    config->bus(hexapod_can::CanBus::kLeft).interface_name == "can0",
    "left bus must use can0");
  failures += check(
    config->bus(hexapod_can::CanBus::kRight).interface_name == "can1",
    "right bus must use can1");

  const auto * left_front = config->motor(0);
  failures += check(left_front != nullptr, "motor index 0 must exist");
  if (left_front != nullptr) {
    failures += check(left_front->joint_name == "lf_coxa_joint", "index 0 joint mismatch");
    failures += check(left_front->bus == hexapod_can::CanBus::kLeft, "index 0 bus mismatch");
    failures += check(left_front->command_id == 0x11, "index 0 command ID mismatch");
    failures += check(left_front->feedback_id == 0x16, "index 0 feedback ID mismatch");
    failures += check(
      std::fabs(left_front->limits.position_max - 12.5F) < 1.0e-6F,
      "DM4310 position limit mismatch");
  }

  const auto * right_front = config->find_feedback(hexapod_can::CanBus::kRight, 0x16);
  failures += check(right_front != nullptr, "right feedback ID 0x16 must exist");
  if (right_front != nullptr) {
    failures += check(right_front->index == 9, "right feedback ID 0x16 must map to index 9");
  }

  const auto left_index = config->find_joint("lf_coxa_joint");
  const auto right_index = config->find_joint("rf_coxa_joint");
  failures += check(left_index && *left_index == 0, "left joint lookup mismatch");
  failures += check(right_index && *right_index == 9, "right joint lookup mismatch");
  failures += check(!config->find_joint("missing_joint"), "unknown joint must not resolve");
  failures += check(config->motor(18) == nullptr, "out-of-range motor must not resolve");

  if (failures == 0) {
    std::cout << "motor_bus_config tests passed\n";
  }
  return failures == 0 ? 0 : 1;
}
