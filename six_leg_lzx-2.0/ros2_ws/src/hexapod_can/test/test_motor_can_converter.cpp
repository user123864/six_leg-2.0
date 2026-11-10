#include "hexapod_can/motor_can_converter.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>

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

int main()
{
  int failures = 0;
  const auto motor = motor_can::MotorCanConverter::dm4310(0x11);

  const auto frame = motor.encode(100.0F, 1.0F, 0.0F, 0.0F, 0.0F);
  failures += check(frame.has_value(), "valid command must encode");
  if (frame) {
    failures += check(frame->id == 0x11, "CAN ID must be preserved");
    failures += check(frame->dlc == 8, "MIT command must contain 8 bytes");
    failures += check(
      frame->data == std::array<std::uint8_t, 8>{
        0x7F, 0xFF, 0x7F, 0xF3, 0x33, 0x33, 0x37, 0xFF},
      "nominal command bytes must match the DM4310 protocol");
  }

  const auto saturated = motor.encode(600.0F, 6.0F, 20.0F, 40.0F, 20.0F);
  failures += check(saturated.has_value(), "finite out-of-range values must clamp");
  if (saturated) {
    failures += check(
      saturated->data == std::array<std::uint8_t, 8>{
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},
      "positive saturation bytes must be all 0xFF");
  }

  const auto invalid_value = motor.encode(
    10.0F,
    1.0F,
    std::numeric_limits<float>::quiet_NaN(),
    0.0F,
    0.0F);
  failures += check(!invalid_value.has_value(), "NaN must be rejected");

  const auto invalid_id = motor_can::MotorCanConverter::dm4310(0x800);
  failures += check(
    !invalid_id.encode(10.0F, 1.0F, 0.0F, 0.0F, 0.0F).has_value(),
    "an extended or invalid standard CAN ID must be rejected");

  const auto enable = motor.encode_lifecycle_command(
    motor_can::MotorLifecycleCommand::kEnable);
  const auto disable = motor.encode_lifecycle_command(
    motor_can::MotorLifecycleCommand::kDisable);
  const auto set_zero = motor.encode_lifecycle_command(
    motor_can::MotorLifecycleCommand::kSetZeroPosition);
  failures += check(enable.has_value(), "enable command must encode");
  failures += check(disable.has_value(), "disable command must encode");
  failures += check(set_zero.has_value(), "set-zero command must encode");
  if (enable && disable && set_zero) {
    failures += check(enable->id == 0x11, "enable command ID must be preserved");
    failures += check(
      enable->data == std::array<std::uint8_t, 8>{
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC},
      "enable payload mismatch");
    failures += check(disable->data[7] == 0xFD, "disable command byte mismatch");
    failures += check(set_zero->data[7] == 0xFE, "set-zero command byte mismatch");
  }
  failures += check(
    !motor.encode_lifecycle_command(
      static_cast<motor_can::MotorLifecycleCommand>(0x00)),
    "unknown lifecycle command must be rejected");
  failures += check(
    !invalid_id.encode_lifecycle_command(
      motor_can::MotorLifecycleCommand::kEnable),
    "lifecycle command must reject an invalid CAN ID");

  const std::array<std::uint8_t, 8> feedback_payload{
    0x01, 0x80, 0x00, 0x80, 0x08, 0x00, 0x00, 0x00};
  const auto feedback = motor.decode_feedback(
    feedback_payload.data(), feedback_payload.size());
  failures += check(feedback.has_value(), "valid feedback must decode");
  if (feedback) {
    failures += check(
      near(feedback->position, 0.0F, 25.0F / 65535.0F),
      "feedback position must decode within one quantization step");
    failures += check(
      near(feedback->velocity, 0.0F, 60.0F / 4095.0F),
      "feedback velocity must decode within one quantization step");
    failures += check(
      near(feedback->torque, 0.0F, 20.0F / 4095.0F),
      "feedback torque must decode within one quantization step");
  }
  failures += check(
    !motor.decode_feedback(feedback_payload.data(), 5).has_value(),
    "short feedback payload must be rejected");
  failures += check(
    !motor.decode_feedback(nullptr, feedback_payload.size()).has_value(),
    "null feedback payload must be rejected");
  failures += check(
    !invalid_id.decode_feedback(
      feedback_payload.data(), feedback_payload.size()).has_value(),
    "feedback must be rejected for invalid motor configuration");

  if (failures == 0) {
    std::cout << "motor_can_converter tests passed\n";
  }
  return failures == 0 ? 0 : 1;
}
