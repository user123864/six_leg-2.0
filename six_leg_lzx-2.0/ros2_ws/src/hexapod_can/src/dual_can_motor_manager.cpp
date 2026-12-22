#include "hexapod_can/dual_can_motor_manager.h"

#include <utility>

namespace hexapod_can {
namespace {

void set_error(std::string * output, const std::string & message)
{
  if (output != nullptr) {
    *output = message;
  }
}

const char * bus_name(CanBus bus) noexcept
{
  return bus == CanBus::kLeft ? "left" : "right";
}

JointFeedbackResult feedback_error(
  FeedbackStatus status,
  const std::string & message)
{
  JointFeedbackResult result;
  result.status = status;
  result.error = message;
  return result;
}

}  // namespace

DualCanMotorManager::DualCanMotorManager(MotorBusConfig config)
: config_(std::move(config))
{
}

bool DualCanMotorManager::open(std::string * error)
{
  return open(
    config_.bus(CanBus::kLeft).interface_name,
    config_.bus(CanBus::kRight).interface_name,
    error);
}

bool DualCanMotorManager::open(
  const std::string & left_interface,
  const std::string & right_interface,
  std::string * error)
{
  if (left_interface_.is_open() || right_interface_.is_open()) {
    set_error(error, "Dual CAN motor manager is already open");
    return false;
  }
  if (left_interface == right_interface) {
    set_error(error, "Left and right CAN interfaces must be different");
    return false;
  }

  std::string transport_error;
  if (!left_interface_.open(left_interface, &transport_error)) {
    set_error(error, "Failed to open left CAN bus: " + transport_error);
    return false;
  }
  if (!right_interface_.open(right_interface, &transport_error)) {
    left_interface_.close();
    set_error(error, "Failed to open right CAN bus: " + transport_error);
    return false;
  }

  if (error != nullptr) {
    error->clear();
  }
  return true;
}

void DualCanMotorManager::close() noexcept
{
  right_interface_.close();
  left_interface_.close();
}

bool DualCanMotorManager::is_open() const noexcept
{
  return left_interface_.is_open() && right_interface_.is_open();
}

const MotorBusConfig & DualCanMotorManager::config() const noexcept
{
  return config_;
}

std::optional<RoutedCommandFrame> DualCanMotorManager::encode_command(
  std::size_t motor_index,
  const MotorCommand & command,
  std::string * error) const
{
  const auto * motor = config_.motor(motor_index);
  if (motor == nullptr) {
    set_error(error, "Motor index is outside the configured range");
    return std::nullopt;
  }

  const motor_can::MotorCanConverter converter(motor->command_id, motor->limits);
  const auto frame = converter.encode(
    command.kp,
    command.kd,
    command.position,
    command.velocity,
    command.torque);
  if (!frame) {
    set_error(error, "Motor command contains invalid values or limits");
    return std::nullopt;
  }

  if (error != nullptr) {
    error->clear();
  }
  return RoutedCommandFrame{motor->bus, *frame};
}

bool DualCanMotorManager::send_command(
  std::size_t motor_index,
  const MotorCommand & command,
  std::string * error) const
{
  const auto routed = encode_command(motor_index, command, error);
  if (!routed) {
    return false;
  }

  std::string transport_error;
  if (!interface(routed->bus).send(routed->frame, &transport_error)) {
    set_error(
      error,
      std::string{"Failed to send motor command on "} + bus_name(routed->bus) +
      " bus: " + transport_error);
    return false;
  }

  if (error != nullptr) {
    error->clear();
  }
  return true;
}

std::optional<RoutedCommandFrame> DualCanMotorManager::encode_lifecycle_command(
  std::size_t motor_index,
  motor_can::MotorLifecycleCommand command,
  std::string * error) const
{
  const auto * motor = config_.motor(motor_index);
  if (motor == nullptr) {
    set_error(error, "Motor index is outside the configured range");
    return std::nullopt;
  }

  const motor_can::MotorCanConverter converter(motor->command_id, motor->limits);
  const auto frame = converter.encode_lifecycle_command(command);
  if (!frame) {
    set_error(error, "Motor lifecycle command or configuration is invalid");
    return std::nullopt;
  }

  if (error != nullptr) {
    error->clear();
  }
  return RoutedCommandFrame{motor->bus, *frame};
}

bool DualCanMotorManager::send_lifecycle_command(
  std::size_t motor_index,
  motor_can::MotorLifecycleCommand command,
  std::string * error) const
{
  const auto routed = encode_lifecycle_command(motor_index, command, error);
  if (!routed) {
    return false;
  }

  std::string transport_error;
  if (!interface(routed->bus).send(routed->frame, &transport_error)) {
    set_error(
      error,
      std::string{"Failed to send motor lifecycle command on "} +
      bus_name(routed->bus) + " bus: " + transport_error);
    return false;
  }

  if (error != nullptr) {
    error->clear();
  }
  return true;
}

bool DualCanMotorManager::enable_motor(
  std::size_t motor_index,
  std::string * error) const
{
  return send_lifecycle_command(
    motor_index, motor_can::MotorLifecycleCommand::kEnable, error);
}

bool DualCanMotorManager::disable_motor(
  std::size_t motor_index,
  std::string * error) const
{
  return send_lifecycle_command(
    motor_index, motor_can::MotorLifecycleCommand::kDisable, error);
}

bool DualCanMotorManager::set_zero_position(
  std::size_t motor_index,
  std::string * error) const
{
  return send_lifecycle_command(
    motor_index, motor_can::MotorLifecycleCommand::kSetZeroPosition, error);
}

JointFeedbackResult DualCanMotorManager::decode_feedback(
  CanBus bus,
  const CanFrame & frame) const
{
  if (!is_valid_standard_data_frame(frame)) {
    return feedback_error(
      FeedbackStatus::kDecodeError,
      "Feedback is not a valid standard CAN data frame");
  }

  const auto * motor = config_.find_feedback(bus, frame.id);
  if (motor == nullptr) {
    return feedback_error(
      FeedbackStatus::kUnknownId,
      std::string{"Unknown feedback CAN ID on "} + bus_name(bus) + " bus");
  }

  const motor_can::MotorCanConverter converter(motor->command_id, motor->limits);
  const auto decoded = converter.decode_feedback(frame.data.data(), frame.dlc);
  if (!decoded) {
    return feedback_error(
      FeedbackStatus::kDecodeError,
      "Motor feedback payload is incomplete or invalid");
  }

  JointFeedbackResult result;
  result.status = FeedbackStatus::kFeedback;
  result.motor_index = motor->index;
  result.feedback = *decoded;
  return result;
}

JointFeedbackResult DualCanMotorManager::receive_feedback(
  CanBus bus,
  std::chrono::milliseconds timeout) const
{
  const auto received = interface(bus).receive(timeout);
  if (received.status == ReceiveStatus::kTimeout) {
    JointFeedbackResult result;
    result.status = FeedbackStatus::kTimeout;
    return result;
  }
  if (received.status == ReceiveStatus::kError) {
    return feedback_error(FeedbackStatus::kTransportError, received.error);
  }
  auto result = decode_feedback(bus, received.frame);
  result.received_at = received.received_at;
  result.local_sender = received.local_sender;
  return result;
}

SocketCanInterface & DualCanMotorManager::interface(CanBus bus) noexcept
{
  return bus == CanBus::kLeft ? left_interface_ : right_interface_;
}

const SocketCanInterface & DualCanMotorManager::interface(CanBus bus) const noexcept
{
  return bus == CanBus::kLeft ? left_interface_ : right_interface_;
}

}  // namespace hexapod_can
