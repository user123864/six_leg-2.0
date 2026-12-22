#include "hexapod_can/motor_bus_config.h"

#include <cmath>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <yaml-cpp/yaml.h>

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
    failures += check(left_front->command_id == 0x01, "index 0 command ID mismatch");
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

  auto fixture = YAML::LoadFile(argv[1]);
  auto limits = fixture["motors"][0]["operating_limits"];
  limits["position_min_rad"] = -0.8;
  limits["position_max_rad"] = 0.9;
  limits["kp_max"] = 20.0;
  limits["kd_max"] = 2.0;
  const auto temporary = std::filesystem::temp_directory_path() /
    ("hexapod-config-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".yaml");
  const auto load_fixture = [&]() {
      {std::ofstream stream(temporary); stream << fixture;}
      return hexapod_can::MotorBusConfig::load_yaml(temporary.string(), &error);
    };
  fixture["motors"][0]["feedback_id"] = 0x70;
  failures += check(static_cast<bool>(load_fixture()), "MST_ID must be independent of ESC_ID");
  fixture["motors"][0]["feedback_id"] = fixture["motors"][1]["feedback_id"].as<int>();
  failures += check(!load_fixture(), "duplicate feedback IDs must be rejected");
  fixture["motors"][0]["feedback_id"] = fixture["motors"][1]["command_id"].as<int>();
  failures += check(!load_fixture(), "command/feedback overlap must be rejected");
  fixture["motors"][0]["feedback_id"] = 0x7FF;
  failures += check(!load_fixture(), "parameter-service address must be reserved");
  fixture["motors"][0]["feedback_id"] = 0x16;
  auto imported = load_fixture();
  failures += check(imported && imported->motor(0)->operating_limits &&
    imported->motor(0)->operating_limits->kp_max == 20.0,
    "legacy position and gain constraints must be parsed");
  if (imported) {
    auto motor = *imported->motor(0);
    failures += check(!motor.joint_position_limits(), "legacy direction is not URDF calibration");
    motor.calibration = hexapod_can::JointCalibration{-1, 0.2, 1.0, 1.0};
    const auto interval = *motor.joint_position_limits();
    failures += check(std::abs(interval.first + 0.7) < 1e-6 &&
      std::abs(interval.second - 1.0) < 1e-6,
      "asymmetric motor interval must transform correctly for reversed direction and nonzero origin");
  }
  limits["position_min_rad"] = 1.0;
  failures += check(!load_fixture(), "reversed motor position interval must be rejected");
  limits["position_min_rad"] = -0.8;
  limits["kp_max"] = 501.0;
  failures += check(!load_fixture(), "gain limit beyond the wire protocol must be rejected");
  limits["kp_max"] = 20.0;
  limits["position_max_rad"] = std::numeric_limits<double>::quiet_NaN();
  failures += check(!load_fixture(), "non-finite motor position constraint must be rejected");
  std::filesystem::remove(temporary);

  if (failures == 0) {
    std::cout << "motor_bus_config tests passed\n";
  }
  return failures == 0 ? 0 : 1;
}
