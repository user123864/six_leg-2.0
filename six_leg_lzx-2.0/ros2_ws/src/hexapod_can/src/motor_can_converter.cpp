#include "hexapod_can/motor_can_converter.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace motor_can {

FirmwareState firmware_state(std::uint16_t id, std::uint8_t raw, bool nibble_only) noexcept
{
  const auto low = static_cast<std::uint8_t>(id & 0x0F);
  if ((raw & 0x0F) != low) {return FirmwareState::Ambiguous;}
  // J4310 V1.1 manual V1.3 p12: D[0] = ID | (ERR << 4),
  // ID is the low eight bits of CAN_ID; ERR also includes faults 3, 4, 5.
  // An ID bit can hide an ERR bit, including a fault bit. Enumerate all
  // valid candidates rather than treating a matching enable bit as proof.
  constexpr std::array<unsigned, 12> statuses{0, 1, 3, 4, 5, 8, 9, 10, 11, 12, 13, 14};
  const auto classify = [](unsigned code) {
      if (code == 0) {return FirmwareState::Disabled;}
      if (code == 1) {return FirmwareState::Enabled;}
      if (code == 3 || code == 4 || code == 5 || (code >= 8 && code <= 14)) {
        return FirmwareState::Fault;
      }
      return FirmwareState::Ambiguous;
    };
  if (nibble_only) {
    return classify(raw >> 4);
  }
  bool found = false;
  auto result = FirmwareState::Ambiguous;
  for (const auto code : statuses) {
    if (raw != (low | (code << 4)) && raw != ((id & 0xFF) | (code << 4))) {continue;}
    const auto candidate = classify(code);
    if (found && candidate != result) {return FirmwareState::Ambiguous;}
    result = candidate;
    found = true;
  }
  return result;
}
namespace {

constexpr float kKpMin = 0.0F;
constexpr float kKpMax = 500.0F;
constexpr float kKdMin = 0.0F;
constexpr float kKdMax = 5.0F;
constexpr std::uint16_t kMaxStandardCanId = 0x7FFU;
constexpr std::size_t kFeedbackMinSize = 6;

bool positive_finite(float value) noexcept
{
  return std::isfinite(value) && value > 0.0F;
}

bool all_finite(float kp, float kd, float q, float dq, float tau) noexcept
{
  return std::isfinite(kp) && std::isfinite(kd) &&
         std::isfinite(q) && std::isfinite(dq) && std::isfinite(tau);
}

std::uint16_t float_to_uint(
  float value,
  float minimum,
  float maximum,
  std::uint8_t bits) noexcept
{
  const float clamped = std::max(minimum, std::min(maximum, value));
  const float normalized = (clamped - minimum) / (maximum - minimum);
  const auto integer_max = (std::uint32_t{1} << bits) - 1U;
  return static_cast<std::uint16_t>(
    normalized * static_cast<float>(integer_max));
}

float uint_to_float(
  std::uint16_t value,
  float minimum,
  float maximum,
  std::uint8_t bits) noexcept
{
  const auto integer_max = (std::uint32_t{1} << bits) - 1U;
  const float normalized =
    static_cast<float>(value) / static_cast<float>(integer_max);
  return normalized * (maximum - minimum) + minimum;
}

}  // namespace

MotorCanConverter::MotorCanConverter(
  std::uint16_t can_id,
  MotorLimits limits) noexcept
: can_id_(can_id), limits_(limits)
{
}

MotorCanConverter MotorCanConverter::dm4310(std::uint16_t can_id) noexcept
{
  // DM4310: q +/-12.5 rad, dq +/-30 rad/s, tau +/-10 N*m.
  return MotorCanConverter(can_id, MotorLimits{12.5F, 30.0F, 10.0F});
}

bool MotorCanConverter::valid() const noexcept
{
  return can_id_ <= kMaxStandardCanId &&
         positive_finite(limits_.position_max) &&
         positive_finite(limits_.velocity_max) &&
         positive_finite(limits_.torque_max);
}

std::optional<CanFrame> MotorCanConverter::encode(
  float kp,
  float kd,
  float q,
  float dq,
  float tau) const noexcept
{
  if (!valid() || !all_finite(kp, kd, q, dq, tau)) {
    return std::nullopt;
  }

  const std::uint16_t q_raw = float_to_uint(
    q, -limits_.position_max, limits_.position_max, 16);
  const std::uint16_t dq_raw = float_to_uint(
    dq, -limits_.velocity_max, limits_.velocity_max, 12);
  const std::uint16_t kp_raw = float_to_uint(kp, kKpMin, kKpMax, 12);
  const std::uint16_t kd_raw = float_to_uint(kd, kKdMin, kKdMax, 12);
  const std::uint16_t tau_raw = float_to_uint(
    tau, -limits_.torque_max, limits_.torque_max, 12);

  CanFrame frame{};
  frame.id = can_id_;
  frame.dlc = 8;

  frame.data[0] = static_cast<std::uint8_t>(q_raw >> 8);
  frame.data[1] = static_cast<std::uint8_t>(q_raw & 0xFFU);
  frame.data[2] = static_cast<std::uint8_t>(dq_raw >> 4);
  frame.data[3] = static_cast<std::uint8_t>(
    ((dq_raw & 0x0FU) << 4) | ((kp_raw >> 8) & 0x0FU));
  frame.data[4] = static_cast<std::uint8_t>(kp_raw & 0xFFU);
  frame.data[5] = static_cast<std::uint8_t>(kd_raw >> 4);
  frame.data[6] = static_cast<std::uint8_t>(
    ((kd_raw & 0x0FU) << 4) | ((tau_raw >> 8) & 0x0FU));
  frame.data[7] = static_cast<std::uint8_t>(tau_raw & 0xFFU);

  return frame;
}

std::optional<CanFrame> MotorCanConverter::encode_lifecycle_command(
  MotorLifecycleCommand command) const noexcept
{
  if (!valid()) {
    return std::nullopt;
  }

  switch (command) {
    case MotorLifecycleCommand::kEnable:
    case MotorLifecycleCommand::kDisable:
    case MotorLifecycleCommand::kSetZeroPosition:
      break;
    default:
      return std::nullopt;
  }

  CanFrame frame{};
  frame.id = can_id_;
  frame.dlc = 8;
  frame.data.fill(0xFFU);
  frame.data[7] = static_cast<std::uint8_t>(command);
  return frame;
}

std::optional<MotorFeedback> MotorCanConverter::decode_feedback(
  const std::uint8_t * data,
  std::size_t size) const noexcept
{
  if (!valid() || data == nullptr || size < kFeedbackMinSize) {
    return std::nullopt;
  }

  const std::uint16_t position_raw =
    (static_cast<std::uint16_t>(data[1]) << 8) | data[2];
  const std::uint16_t velocity_raw =
    (static_cast<std::uint16_t>(data[3]) << 4) | (data[4] >> 4);
  const std::uint16_t torque_raw =
    (static_cast<std::uint16_t>(data[4] & 0x0FU) << 8) | data[5];

  return MotorFeedback{
    uint_to_float(
      position_raw, -limits_.position_max, limits_.position_max, 16),
    uint_to_float(
      velocity_raw, -limits_.velocity_max, limits_.velocity_max, 12),
    uint_to_float(
      torque_raw, -limits_.torque_max, limits_.torque_max, 12),
    data[0],
  };
}

}  // namespace motor_can
