#include "hexapod_hardware/hexapod_system_hardware.h"

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <limits>
#include <memory>
#include <set>
#include <string>

namespace hexapod_hardware {
namespace {

constexpr const char * kLoggerName = "hexapod_system_hardware";
constexpr const char * kHwIfKp = "kp";
constexpr const char * kHwIfKd = "kd";
constexpr std::size_t kMaxFeedbackFramesPerBusPerRead = 64;

constexpr std::array<const char *, 18> kExpectedJoints{
  "lf_coxa_joint",
  "lf_femur_joint",
  "lf_tibia_joint",
  "lm_coxa_joint",
  "lm_femur_joint",
  "lm_tibia_joint",
  "lr_coxa_joint",
  "lr_femur_joint",
  "lr_tibia_joint",
  "rf_coxa_joint",
  "rf_femur_joint",
  "rf_tibia_joint",
  "rm_coxa_joint",
  "rm_femur_joint",
  "rm_tibia_joint",
  "rr_coxa_joint",
  "rr_femur_joint",
  "rr_tibia_joint"};

template<std::size_t Size>
bool has_exact_interfaces(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces,
  const std::array<const char *, Size> & expected)
{
  if (interfaces.size() != expected.size()) {
    return false;
  }

  std::set<std::string> actual_names;
  for (const auto & interface : interfaces) {
    actual_names.insert(interface.name);
  }
  const std::set<std::string> expected_names(expected.begin(), expected.end());
  return actual_names == expected_names;
}

bool is_virtual_can_interface(const std::string & name)
{
  constexpr const char * prefix = "vcan";
  constexpr std::size_t prefix_size = 4;
  if (name.size() <= prefix_size || name.compare(0, prefix_size, prefix) != 0) {
    return false;
  }
  return std::all_of(
    name.begin() + static_cast<std::ptrdiff_t>(prefix_size),
    name.end(),
    [](unsigned char character) {return std::isdigit(character) != 0;});
}

}  // namespace

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  const auto dry_run = info_.hardware_parameters.find("dry_run");
  if (dry_run == info_.hardware_parameters.end() ||
    (dry_run->second != "true" && dry_run->second != "false"))
  {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLoggerName),
      "Hardware parameter 'dry_run' must be 'true' or 'false'");
    return CallbackReturn::ERROR;
  }
  dry_run_ = dry_run->second == "true";

  if (info_.joints.size() != kJointCount) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kLoggerName),
      "Expected %zu joints, received %zu",
      kJointCount,
      info_.joints.size());
    return CallbackReturn::ERROR;
  }

  constexpr std::array<const char *, 3> expected_state_interfaces{
    hardware_interface::HW_IF_POSITION,
    hardware_interface::HW_IF_VELOCITY,
    hardware_interface::HW_IF_EFFORT};
  constexpr std::array<const char *, 5> expected_command_interfaces{
    hardware_interface::HW_IF_POSITION,
    hardware_interface::HW_IF_VELOCITY,
    hardware_interface::HW_IF_EFFORT,
    kHwIfKp,
    kHwIfKd};

  for (std::size_t index = 0; index < kJointCount; ++index) {
    const auto & joint = info_.joints[index];
    if (joint.name != kExpectedJoints[index]) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Joint %zu must be '%s', received '%s'",
        index,
        kExpectedJoints[index],
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    if (!has_exact_interfaces(joint.state_interfaces, expected_state_interfaces)) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Joint '%s' must expose position, velocity and effort state interfaces",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    if (!has_exact_interfaces(joint.command_interfaces, expected_command_interfaces)) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Joint '%s' must expose position, velocity, effort, kp and kd command interfaces",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
  }

  if (!dry_run_) {
    const auto motor_config = info_.hardware_parameters.find("motor_config");
    const auto left_interface = info_.hardware_parameters.find("left_can_interface");
    const auto right_interface = info_.hardware_parameters.find("right_can_interface");
    if (motor_config == info_.hardware_parameters.end() ||
      left_interface == info_.hardware_parameters.end() ||
      right_interface == info_.hardware_parameters.end())
    {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Virtual CAN mode requires motor_config, left_can_interface and right_can_interface");
      return CallbackReturn::ERROR;
    }

    motor_config_path_ = motor_config->second;
    left_can_interface_ = left_interface->second;
    right_can_interface_ = right_interface->second;
    if (!is_virtual_can_interface(left_can_interface_) ||
      !is_virtual_can_interface(right_can_interface_))
    {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Non-dry-run mode is currently restricted to vcan interfaces; received '%s' and '%s'",
        left_can_interface_.c_str(),
        right_can_interface_.c_str());
      return CallbackReturn::ERROR;
    }
    if (left_can_interface_ == right_can_interface_) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Left and right virtual CAN interfaces must be different");
      return CallbackReturn::ERROR;
    }

    std::string config_error;
    const auto config = hexapod_can::MotorBusConfig::load_yaml(
      motor_config_path_, &config_error);
    if (!config) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Failed to load motor configuration: %s",
        config_error.c_str());
      return CallbackReturn::ERROR;
    }
    if (config->motors().size() != kJointCount) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Motor configuration must contain exactly %zu motors",
        kJointCount);
      return CallbackReturn::ERROR;
    }
    for (std::size_t index = 0; index < kJointCount; ++index) {
      const auto * motor = config->motor(index);
      if (motor == nullptr || motor->joint_name != kExpectedJoints[index]) {
        RCLCPP_ERROR(
          rclcpp::get_logger(kLoggerName),
          "Motor configuration index %zu does not match joint '%s'",
          index,
          kExpectedJoints[index]);
        return CallbackReturn::ERROR;
      }
    }
    motor_manager_ = std::make_unique<hexapod_can::DualCanMotorManager>(*config);
  }

  reset_state_to_nan();
  reset_commands_to_zero();
  if (dry_run_) {
    RCLCPP_INFO(
      rclcpp::get_logger(kLoggerName),
      "Initialized 18-joint hardware interface in dry-run mode; CAN I/O is disabled");
  } else {
    RCLCPP_INFO(
      rclcpp::get_logger(kLoggerName),
      "Initialized 18-joint hardware interface for virtual CAN only (%s, %s)",
      left_can_interface_.c_str(),
      right_can_interface_.c_str());
  }
  return CallbackReturn::SUCCESS;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (motor_manager_) {
    std::string error;
    if (!motor_manager_->open(left_can_interface_, right_can_interface_, &error)) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Failed to open virtual CAN interfaces: %s",
        error.c_str());
      return CallbackReturn::ERROR;
    }
  }
  state_position_.fill(0.0);
  state_velocity_.fill(0.0);
  state_effort_.fill(0.0);
  reset_commands_to_zero();
  return CallbackReturn::SUCCESS;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (motor_manager_) {
    motor_manager_->close();
  }
  reset_state_to_nan();
  reset_commands_to_zero();
  return CallbackReturn::SUCCESS;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  command_position_ = state_position_;
  command_velocity_.fill(0.0);
  command_effort_.fill(0.0);
  command_kp_.fill(0.0);
  command_kd_.fill(0.0);

  if (motor_manager_) {
    std::size_t enabled_count = 0;
    for (; enabled_count < kJointCount; ++enabled_count) {
      std::string error;
      if (!motor_manager_->enable_motor(enabled_count, &error)) {
        RCLCPP_ERROR(
          rclcpp::get_logger(kLoggerName),
          "Failed to enable motor %zu on virtual CAN: %s",
          enabled_count,
          error.c_str());
        for (std::size_t rollback = 0; rollback < enabled_count; ++rollback) {
          std::string ignored_error;
          (void)motor_manager_->disable_motor(rollback, &ignored_error);
        }
        return CallbackReturn::ERROR;
      }
    }
  }
  return CallbackReturn::SUCCESS;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  bool disabled = true;
  if (motor_manager_) {
    for (std::size_t index = 0; index < kJointCount; ++index) {
      std::string error;
      if (!motor_manager_->disable_motor(index, &error)) {
        disabled = false;
        RCLCPP_ERROR(
          rclcpp::get_logger(kLoggerName),
          "Failed to disable motor %zu on virtual CAN: %s",
          index,
          error.c_str());
      }
    }
  }
  reset_commands_to_zero();
  return disabled ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

std::vector<hardware_interface::StateInterface>
HexapodSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(kJointCount * 3);
  for (std::size_t index = 0; index < kJointCount; ++index) {
    const auto & name = info_.joints[index].name;
    interfaces.emplace_back(
      name, hardware_interface::HW_IF_POSITION, &state_position_[index]);
    interfaces.emplace_back(
      name, hardware_interface::HW_IF_VELOCITY, &state_velocity_[index]);
    interfaces.emplace_back(
      name, hardware_interface::HW_IF_EFFORT, &state_effort_[index]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface>
HexapodSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(kJointCount * 5);
  for (std::size_t index = 0; index < kJointCount; ++index) {
    const auto & name = info_.joints[index].name;
    interfaces.emplace_back(
      name, hardware_interface::HW_IF_POSITION, &command_position_[index]);
    interfaces.emplace_back(
      name, hardware_interface::HW_IF_VELOCITY, &command_velocity_[index]);
    interfaces.emplace_back(
      name, hardware_interface::HW_IF_EFFORT, &command_effort_[index]);
    interfaces.emplace_back(name, kHwIfKp, &command_kp_[index]);
    interfaces.emplace_back(name, kHwIfKd, &command_kd_[index]);
  }
  return interfaces;
}

hardware_interface::return_type HexapodSystemHardware::read(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{
  if (dry_run_) {
    return hardware_interface::return_type::OK;
  }
  if (!motor_manager_ || !motor_manager_->is_open()) {
    return hardware_interface::return_type::ERROR;
  }
  return receive_available_feedback(hexapod_can::CanBus::kLeft) &&
         receive_available_feedback(hexapod_can::CanBus::kRight) ?
         hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

hardware_interface::return_type HexapodSystemHardware::write(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{
  if (dry_run_) {
    // Dry-run loopback makes the ROS command path observable without opening
    // SocketCAN or sending motor frames. kp and kd remain command-only values.
    state_position_ = command_position_;
    state_velocity_ = command_velocity_;
    state_effort_ = command_effort_;
    return hardware_interface::return_type::OK;
  }
  if (!motor_manager_ || !motor_manager_->is_open()) {
    return hardware_interface::return_type::ERROR;
  }

  for (std::size_t index = 0; index < kJointCount; ++index) {
    const hexapod_can::MotorCommand command{
      static_cast<float>(command_kp_[index]),
      static_cast<float>(command_kd_[index]),
      static_cast<float>(command_position_[index]),
      static_cast<float>(command_velocity_[index]),
      static_cast<float>(command_effort_[index])};
    std::string error;
    if (!motor_manager_->send_command(index, command, &error)) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Failed to send command for motor %zu on virtual CAN: %s",
        index,
        error.c_str());
      return hardware_interface::return_type::ERROR;
    }
  }
  return hardware_interface::return_type::OK;
}

bool HexapodSystemHardware::receive_available_feedback(hexapod_can::CanBus bus)
{
  for (std::size_t count = 0; count < kMaxFeedbackFramesPerBusPerRead; ++count) {
    const auto result = motor_manager_->receive_feedback(bus, std::chrono::milliseconds{0});
    switch (result.status) {
      case hexapod_can::FeedbackStatus::kFeedback:
        if (result.motor_index >= kJointCount) {
          RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "Decoded feedback motor index is outside the 18-joint range");
          return false;
        }
        state_position_[result.motor_index] = result.feedback.position;
        state_velocity_[result.motor_index] = result.feedback.velocity;
        state_effort_[result.motor_index] = result.feedback.torque;
        break;
      case hexapod_can::FeedbackStatus::kTimeout:
        return true;
      case hexapod_can::FeedbackStatus::kUnknownId:
      case hexapod_can::FeedbackStatus::kDecodeError:
        RCLCPP_WARN(
          rclcpp::get_logger(kLoggerName),
          "Ignored virtual CAN feedback frame: %s",
          result.error.c_str());
        break;
      case hexapod_can::FeedbackStatus::kTransportError:
        RCLCPP_ERROR(
          rclcpp::get_logger(kLoggerName),
          "Virtual CAN receive failed: %s",
          result.error.c_str());
        return false;
    }
  }
  return true;
}

void HexapodSystemHardware::reset_state_to_nan() noexcept
{
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  state_position_.fill(nan);
  state_velocity_.fill(nan);
  state_effort_.fill(nan);
}

void HexapodSystemHardware::reset_commands_to_zero() noexcept
{
  command_position_.fill(0.0);
  command_velocity_.fill(0.0);
  command_effort_.fill(0.0);
  command_kp_.fill(0.0);
  command_kd_.fill(0.0);
}

}  // namespace hexapod_hardware

PLUGINLIB_EXPORT_CLASS(
  hexapod_hardware::HexapodSystemHardware,
  hardware_interface::SystemInterface)
