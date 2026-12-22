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
  using State = motor_can::FirmwareState;
  failures += check(motor_can::firmware_state(0x11, 0x11) == State::Ambiguous,
    "overlapping full-ID and status formats must not authorize enable");
  failures += check(motor_can::firmware_state(0x11, 0x01, true) == State::Disabled,
    "verified status format must recognize disable");
  failures += check(motor_can::firmware_state(0x31, 0x11, true) == State::Enabled,
    "verified status format uses low ID nibble");
  failures += check(motor_can::firmware_state(0x21, 0x21) == State::Disabled,
    "unambiguous full ID disable");
  failures += check(motor_can::firmware_state(0x21, 0x31) == State::Ambiguous,
    "full ID enable and official calibration fault 3 overlap");
  failures += check(motor_can::firmware_state(0x21, 0x31, true) == State::Fault,
    "nibble-only fault 3 must not be treated as undefined or enabled");
  failures += check(motor_can::firmware_state(0x11, 0x51) == State::Fault,
    "official faults 4 and 5 remain faults when their exact codes overlap");
  failures += check(motor_can::firmware_state(0x81, 0x81) == State::Ambiguous,
    "ID bit 7 is not by itself proof of a fault");
  failures += check(motor_can::firmware_state(0x11, 0x81, true) == State::Fault,
    "firmware fault must be recognized");
  failures += check(motor_can::firmware_state(0x11, 0x12, true) == State::Ambiguous,
    "wrong motor ID must be rejected");
  for (unsigned id = 0; id <= 0x7FF; ++id) {
    for (const unsigned code : {0U, 1U, 3U, 4U, 5U, 8U, 9U, 10U, 11U, 12U, 13U, 14U}) {
      const auto expected = code == 0 ? State::Disabled : code == 1 ? State::Enabled : State::Fault;
      const auto packed = static_cast<std::uint8_t>((id & 0xFF) | (code << 4));
      const auto decoded = motor_can::firmware_state(id, packed);
      failures += check(decoded == expected || decoded == State::Ambiguous,
        "official full-ID frame must never decode to a contradictory state");
      if (id > 0 && id < 16) {
        failures += check(decoded == expected,
          "official recommended IDs 1..15 must decode every documented status unambiguously");
      }
      const auto nibble = static_cast<std::uint8_t>((id & 15) | (code << 4));
      failures += check(motor_can::firmware_state(id, nibble, true) == expected,
        "verified nibble format must decode every documented status");
    }
  }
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
