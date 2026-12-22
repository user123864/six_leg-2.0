#ifndef HEXAPOD_CAN__MOTOR_CAN_CONVERTER_H_
#define HEXAPOD_CAN__MOTOR_CAN_CONVERTER_H_

#include "hexapod_can/can_frame.h"

#include <cstddef>
#include <cstdint>
#include <optional>

namespace motor_can {

// Compatibility alias for users of the original converter API.
using CanFrame = hexapod_can::CanFrame;

/** Motor-specific physical ranges used by the MIT CAN protocol. */
struct MotorLimits
{
  float position_max;  // rad
  float velocity_max;  // rad/s
  float torque_max;    // N*m
};

/** Physical quantities decoded from one MIT motor feedback payload. */
struct MotorFeedback
{
  float position = 0.0F;  // rad
  float velocity = 0.0F;  // rad/s
  float torque = 0.0F;    // N*m
  std::uint8_t status_and_id = 0;  // raw ID/status byte; ID bits may overlap status
};

enum class FirmwareState { Disabled, Enabled, Fault, Ambiguous };

// Official J4310 V1.1 manual V1.3 p12 specifies ID(low 8 bits) | (ERR << 4).
// Auto decoding also accepts the low-ID-nibble variant, and reports ambiguity
// when documented disabled, enabled, or fault states cannot be distinguished.
FirmwareState firmware_state(std::uint16_t command_id, std::uint8_t status_and_id,
  bool status_nibble_only = false) noexcept;

/** DaMiao MIT-mode lifecycle command byte placed at the end of an FF frame. */
enum class MotorLifecycleCommand : std::uint8_t
{
  kEnable = 0xFC,
  kDisable = 0xFD,
  kSetZeroPosition = 0xFE,
};

/**
 * Encode one MIT motor command.
 *
 * The CAN ID and motor ranges are configured once. The real-time encode()
 * path accepts the five control values kp, kd, q, dq and tau.
 */
class MotorCanConverter
{
public:
  MotorCanConverter(std::uint16_t can_id, MotorLimits limits) noexcept;

  /** Convenience factory for the DM4310 used by this robot. */
  [[nodiscard]] static MotorCanConverter dm4310(std::uint16_t can_id) noexcept;

  /**
   * Convert five motor control values to one MIT CAN command frame.
   *
   * Finite out-of-range values are clamped. NaN, infinity or invalid motor
   * configuration returns std::nullopt.
   */
  [[nodiscard]] std::optional<CanFrame> encode(
    float kp,
    float kd,
    float q,
    float dq,
    float tau) const noexcept;

  /** Encode enable, disable, or set-zero as FF FF FF FF FF FF FF CMD. */
  [[nodiscard]] std::optional<CanFrame> encode_lifecycle_command(
    MotorLifecycleCommand command) const noexcept;

  /**
   * Decode position, velocity and torque from an MIT feedback payload.
   *
   * The currently verified DaMiao payload needs at least six data bytes.
   * CAN bus and feedback-ID routing are handled by the later transport layer.
   */
  [[nodiscard]] std::optional<MotorFeedback> decode_feedback(
    const std::uint8_t * data,
    std::size_t size) const noexcept;

private:
  [[nodiscard]] bool valid() const noexcept;

  std::uint16_t can_id_;
  MotorLimits limits_;
};

}  // namespace motor_can

#endif  // HEXAPOD_CAN__MOTOR_CAN_CONVERTER_H_
