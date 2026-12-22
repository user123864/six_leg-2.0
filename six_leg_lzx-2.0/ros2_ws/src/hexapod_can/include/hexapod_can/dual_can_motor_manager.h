#ifndef HEXAPOD_CAN__DUAL_CAN_MOTOR_MANAGER_H_
#define HEXAPOD_CAN__DUAL_CAN_MOTOR_MANAGER_H_

#include "hexapod_can/motor_bus_config.h"
#include "hexapod_can/socket_can_interface.h"

#include <chrono>
#include <cstddef>
#include <optional>
#include <string>

namespace hexapod_can {

struct MotorCommand
{
  float kp = 0.0F;
  float kd = 0.0F;
  float position = 0.0F;
  float velocity = 0.0F;
  float torque = 0.0F;
};

struct RoutedCommandFrame
{
  CanBus bus = CanBus::kLeft;
  CanFrame frame{};
};

enum class FeedbackStatus
{
  kFeedback,
  kTimeout,
  kUnknownId,
  kDecodeError,
  kTransportError,
};

struct JointFeedbackResult
{
  FeedbackStatus status = FeedbackStatus::kTransportError;
  std::size_t motor_index = 0;
  motor_can::MotorFeedback feedback{};
  std::string error;
  std::chrono::system_clock::time_point received_at{};
  bool local_sender = false;
};

/**
 * Connects the validated motor map, MIT codec, and two SocketCAN interfaces.
 *
 * No ROS node or receive thread is created here. A future hardware layer can
 * run one receive loop per bus and call receive_feedback() with a finite
 * timeout while its write loop calls send_command().
 */
class DualCanMotorManager
{
public:
  explicit DualCanMotorManager(MotorBusConfig config);

  DualCanMotorManager(const DualCanMotorManager &) = delete;
  DualCanMotorManager & operator=(const DualCanMotorManager &) = delete;
  DualCanMotorManager(DualCanMotorManager &&) = delete;
  DualCanMotorManager & operator=(DualCanMotorManager &&) = delete;

  /** Open interface names stored in motors.yaml. */
  [[nodiscard]] bool open(std::string * error = nullptr);

  /** Open explicit names, useful for vcan simulation. */
  [[nodiscard]] bool open(
    const std::string & left_interface,
    const std::string & right_interface,
    std::string * error = nullptr);

  void close() noexcept;
  [[nodiscard]] bool is_open() const noexcept;

  [[nodiscard]] const MotorBusConfig & config() const noexcept;

  /** Pure routing/encoding path; it does not require open CAN interfaces. */
  [[nodiscard]] std::optional<RoutedCommandFrame> encode_command(
    std::size_t motor_index,
    const MotorCommand & command,
    std::string * error = nullptr) const;

  /** Encode and send one command to the mapped left or right bus. */
  [[nodiscard]] bool send_command(
    std::size_t motor_index,
    const MotorCommand & command,
    std::string * error = nullptr) const;

  /** Pure lifecycle-command routing path; it does not require open interfaces. */
  [[nodiscard]] std::optional<RoutedCommandFrame> encode_lifecycle_command(
    std::size_t motor_index,
    motor_can::MotorLifecycleCommand command,
    std::string * error = nullptr) const;

  /** Encode and send one lifecycle command to the mapped bus. */
  [[nodiscard]] bool send_lifecycle_command(
    std::size_t motor_index,
    motor_can::MotorLifecycleCommand command,
    std::string * error = nullptr) const;

  [[nodiscard]] bool enable_motor(
    std::size_t motor_index,
    std::string * error = nullptr) const;

  [[nodiscard]] bool disable_motor(
    std::size_t motor_index,
    std::string * error = nullptr) const;

  [[nodiscard]] bool set_zero_position(
    std::size_t motor_index,
    std::string * error = nullptr) const;

  /** Pure feedback routing/decoding path; it does not require an open socket. */
  [[nodiscard]] JointFeedbackResult decode_feedback(
    CanBus bus,
    const CanFrame & frame) const;

  /** Receive one frame from a selected bus and decode it to a motor index. */
  [[nodiscard]] JointFeedbackResult receive_feedback(
    CanBus bus,
    std::chrono::milliseconds timeout) const;

private:
  [[nodiscard]] SocketCanInterface & interface(CanBus bus) noexcept;
  [[nodiscard]] const SocketCanInterface & interface(CanBus bus) const noexcept;

  MotorBusConfig config_;
  SocketCanInterface left_interface_;
  SocketCanInterface right_interface_;
};

}  // namespace hexapod_can

#endif  // HEXAPOD_CAN__DUAL_CAN_MOTOR_MANAGER_H_
