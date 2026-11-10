#include "hexapod_can/dual_can_motor_manager.h"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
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

bool near(float actual, float expected, float tolerance)
{
  return std::fabs(actual - expected) <= tolerance;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "Usage: test_dual_can_motor_manager MOTORS_YAML\n";
    return 2;
  }

  std::string error;
  const auto config = hexapod_can::MotorBusConfig::load_yaml(argv[1], &error);
  if (!config) {
    std::cerr << error << '\n';
    return 1;
  }

  hexapod_can::DualCanMotorManager manager(*config);
  int failures = 0;
  failures += check(!manager.is_open(), "new manager must be closed");

  const hexapod_can::MotorCommand command{100.0F, 1.0F, 0.0F, 0.0F, 0.0F};
  const auto left_command = manager.encode_command(0, command, &error);
  failures += check(left_command.has_value(), "left command must encode");
  if (left_command) {
    failures += check(
      left_command->bus == hexapod_can::CanBus::kLeft,
      "motor index 0 must route to left bus");
    failures += check(left_command->frame.id == 0x11, "left command ID mismatch");
    failures += check(
      left_command->frame.data == std::array<std::uint8_t, 8>{
        0x7F, 0xFF, 0x7F, 0xF3, 0x33, 0x33, 0x37, 0xFF},
      "left command payload mismatch");
  }

  const auto right_command = manager.encode_command(9, command, &error);
  failures += check(right_command.has_value(), "right command must encode");
  if (right_command) {
    failures += check(
      right_command->bus == hexapod_can::CanBus::kRight,
      "motor index 9 must route to right bus");
    failures += check(right_command->frame.id == 0x11, "right command ID mismatch");
  }

  failures += check(
    !manager.encode_command(18, command, &error),
    "out-of-range motor index must fail");
  const hexapod_can::MotorCommand invalid_command{
    100.0F,
    1.0F,
    std::numeric_limits<float>::quiet_NaN(),
    0.0F,
    0.0F};
  failures += check(
    !manager.encode_command(0, invalid_command, &error),
    "non-finite command must fail");
  failures += check(
    !manager.send_command(0, command, &error),
    "send through closed manager must fail");
  failures += check(!error.empty(), "closed send must explain the error");

  const auto enable = manager.encode_lifecycle_command(
    0, motor_can::MotorLifecycleCommand::kEnable, &error);
  const auto disable = manager.encode_lifecycle_command(
    9, motor_can::MotorLifecycleCommand::kDisable, &error);
  const auto set_zero = manager.encode_lifecycle_command(
    0, motor_can::MotorLifecycleCommand::kSetZeroPosition, &error);
  failures += check(enable.has_value(), "left enable command must encode");
  failures += check(disable.has_value(), "right disable command must encode");
  failures += check(set_zero.has_value(), "left set-zero command must encode");
  if (enable && disable && set_zero) {
    failures += check(
      enable->bus == hexapod_can::CanBus::kLeft,
      "index 0 enable must route to left bus");
    failures += check(
      disable->bus == hexapod_can::CanBus::kRight,
      "index 9 disable must route to right bus");
    failures += check(enable->frame.id == 0x11, "enable command ID mismatch");
    failures += check(disable->frame.id == 0x11, "disable command ID mismatch");
    failures += check(enable->frame.data[7] == 0xFC, "enable command byte mismatch");
    failures += check(disable->frame.data[7] == 0xFD, "disable command byte mismatch");
    failures += check(set_zero->frame.data[7] == 0xFE, "set-zero command byte mismatch");
  }
  failures += check(
    !manager.enable_motor(0, &error),
    "enable through closed manager must fail");
  failures += check(!error.empty(), "closed lifecycle send must explain the error");
  failures += check(
    !manager.encode_lifecycle_command(
      18, motor_can::MotorLifecycleCommand::kEnable, &error),
    "out-of-range lifecycle motor index must fail");

  hexapod_can::CanFrame feedback_frame;
  feedback_frame.id = 0x16;
  feedback_frame.dlc = 8;
  feedback_frame.data = {0x01, 0x80, 0x00, 0x80, 0x08, 0x00, 0x00, 0x00};

  const auto left_feedback = manager.decode_feedback(
    hexapod_can::CanBus::kLeft, feedback_frame);
  failures += check(
    left_feedback.status == hexapod_can::FeedbackStatus::kFeedback,
    "left feedback must decode");
  failures += check(left_feedback.motor_index == 0, "left feedback must map to index 0");
  failures += check(
    near(left_feedback.feedback.position, 0.0F, 25.0F / 65535.0F),
    "left feedback position mismatch");

  const auto right_feedback = manager.decode_feedback(
    hexapod_can::CanBus::kRight, feedback_frame);
  failures += check(
    right_feedback.status == hexapod_can::FeedbackStatus::kFeedback,
    "right feedback must decode");
  failures += check(right_feedback.motor_index == 9, "right feedback must map to index 9");

  feedback_frame.id = 0x7AA;
  const auto unknown_feedback = manager.decode_feedback(
    hexapod_can::CanBus::kLeft, feedback_frame);
  failures += check(
    unknown_feedback.status == hexapod_can::FeedbackStatus::kUnknownId,
    "unknown feedback ID must be reported");

  feedback_frame.id = 0x16;
  feedback_frame.dlc = 5;
  const auto short_feedback = manager.decode_feedback(
    hexapod_can::CanBus::kLeft, feedback_frame);
  failures += check(
    short_feedback.status == hexapod_can::FeedbackStatus::kDecodeError,
    "short feedback must be rejected");

  failures += check(
    !manager.open("vcan0", "vcan0", &error),
    "left and right interfaces must be different");

  if (failures == 0) {
    std::cout << "dual_can_motor_manager tests passed\n";
  }
  return failures == 0 ? 0 : 1;
}
