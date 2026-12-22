#include "hexapod_hardware/hexapod_system_hardware.h"

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <thread>

namespace hexapod_hardware {
namespace {

constexpr const char * kLoggerName = "hexapod_system_hardware";
constexpr const char * kHwIfKp = "kp";
constexpr const char * kHwIfKd = "kd";
constexpr std::size_t kMaxFeedbackFramesPerBusPerRead = 64;
using Return = hardware_interface::return_type;

hexapod_safety::TimeNs monotonic_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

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

bool is_numbered_interface(const std::string & name, const std::string & prefix)
{
  const auto prefix_size = prefix.size();
  if (name.size() <= prefix_size || name.compare(0, prefix_size, prefix) != 0) {
    return false;
  }
  return std::all_of(
    name.begin() + static_cast<std::ptrdiff_t>(prefix_size),
    name.end(),
    [](unsigned char character) {return std::isdigit(character) != 0;});
}

}  // namespace

HexapodSystemHardware::~HexapodSystemHardware()
{
  (void)disable_physical_motors();
}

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
  const auto selected_mode = info_.hardware_parameters.find("can_mode");
  const auto mode = selected_mode == info_.hardware_parameters.end() ?
    std::string{"virtual"} : selected_mode->second;
  physical_ = mode == "physical";
  raw_observe_ = mode == "raw_observe";
  read_only_ = mode == "read_only" || raw_observe_;
  if ((mode != "virtual" && !physical_ && !read_only_) ||
    (dry_run_ && (physical_ || read_only_)))
  {
    RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Invalid combination of can_mode and dry_run");
    return CallbackReturn::ERROR;
  }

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
        "CAN mode requires motor_config, left_can_interface and right_can_interface");
      return CallbackReturn::ERROR;
    }

    motor_config_path_ = motor_config->second;
    left_can_interface_ = left_interface->second;
    right_can_interface_ = right_interface->second;
    const std::string interface_prefix = physical_ || read_only_ ? "can" : "vcan";
    if (!is_numbered_interface(left_can_interface_, interface_prefix) ||
      !is_numbered_interface(right_can_interface_, interface_prefix))
    {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Invalid CAN interfaces for the requested mode: '%s' and '%s'",
        left_can_interface_.c_str(),
        right_can_interface_.c_str());
      return CallbackReturn::ERROR;
    }
    if (left_can_interface_ == right_can_interface_) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Left and right CAN interfaces must be different");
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
      if (physical_ || (read_only_ && !raw_observe_)) {
        if (!motor->calibration) {
          RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Missing calibration for '%s'", motor->joint_name.c_str());
          return CallbackReturn::ERROR;
        }
        const auto & c = *motor->calibration;
        auto & limits = safety_config_.limits[index];
        const auto position = *motor->joint_position_limits();
        limits.position_min = std::max(limits.position_min, position.first);
        limits.position_max = std::min(limits.position_max, position.second);
        if (motor->operating_limits) {
          limits.kp_max = std::min(limits.kp_max, motor->operating_limits->kp_max);
          limits.kd_max = std::min(limits.kd_max, motor->operating_limits->kd_max);
        }
        limits.velocity_max = std::min(limits.velocity_max, c.velocity_limit_rad_s);
        limits.effort_max = std::min(limits.effort_max, c.effort_limit_nm);
        if (limits.position_min >= limits.position_max) {
          RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Empty calibrated travel for '%s'", motor->joint_name.c_str());
          return CallbackReturn::ERROR;
        }
      }
    }
    if ((physical_ || read_only_) &&
      (config->bus(hexapod_can::CanBus::kLeft).interface_name != left_can_interface_ ||
      config->bus(hexapod_can::CanBus::kRight).interface_name != right_can_interface_))
    {
      RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "CAN interfaces do not match the verified motor map");
      return CallbackReturn::ERROR;
    }
    motor_manager_ = std::make_unique<hexapod_can::DualCanMotorManager>(*config);
    if (physical_) {
      // The actuator watchdog below uses CAN receive times. The physical
      // controller separately guards fresh odometry and the e-stop input.
      safety_config_.require_imu = false;
      safety_config_.feedback_timeout_ns = 50000000;
      safety_ = std::make_unique<hexapod_safety::SafetySupervisor>(safety_config_);
    }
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
      "Initialized 18-joint hardware interface in %s mode (%s, %s)",
      mode.c_str(), left_can_interface_.c_str(),
      right_can_interface_.c_str());
  }
  return CallbackReturn::SUCCESS;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (physical_fault_) {return CallbackReturn::ERROR;}
  if (motor_manager_) {
    std::string error;
    if (!motor_manager_->open(left_can_interface_, right_can_interface_, &error)) {
      RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Failed to open CAN interfaces: %s",
        error.c_str());
      return CallbackReturn::ERROR;
    }
  }
  if (physical_ || read_only_) {
    safety_inputs_ = {};
    reset_state_to_nan();
  } else {
    state_position_.fill(0.0);
    state_velocity_.fill(0.0);
    state_effort_.fill(0.0);
  }
  reset_commands_to_zero();
  return CallbackReturn::SUCCESS;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const bool stopped = disable_physical_motors();
  if (motor_manager_) {
    motor_manager_->close();
  }
  reset_state_to_nan();
  reset_commands_to_zero();
  return stopped ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (physical_) {
    if (physical_fault_ || !motor_manager_->is_open()) {return CallbackReturn::ERROR;}
    reset_commands_to_zero();
    reset_state_to_nan();
    safety_inputs_ = {};
    enable_requested_ns_ = ramp_started_ns_ = 0;
    physical_active_ = true;
    if (!disable_physical_motors()) {
      physical_fault_ = true;
      return CallbackReturn::ERROR;
    }
    // Explicit lifecycle activation permits feedback probes. Motion is enabled
    // only once a fresh, safe command is paired with feedback for all joints.
    physical_active_ = true;
    return CallbackReturn::SUCCESS;
  }
  if (read_only_) {return CallbackReturn::SUCCESS;}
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
  if (physical_ || read_only_) {
    reset_commands_to_zero();
    if (safety_) {(void)safety_->disarm(monotonic_now_ns());}
    return disable_physical_motors() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
  }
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

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  return disable_physical_motors() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_error(
  const rclcpp_lifecycle::State & previous_state)
{
  if (!physical_) {return hardware_interface::SystemInterface::on_error(previous_state);}
  physical_fault_ = true;
  (void)disable_physical_motors();
  return CallbackReturn::ERROR;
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
    return physical_ ? physical_failure("CAN interfaces closed") : Return::ERROR;
  }
  if (!receive_available_feedback(hexapod_can::CanBus::kLeft) ||
    !receive_available_feedback(hexapod_can::CanBus::kRight))
  {
    return physical_ ? physical_failure("CAN receive failed") : Return::ERROR;
  }
  if (physical_ || read_only_) {
    const auto now = monotonic_now_ns();
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto & sample = safety_inputs_.joints[i];
      if (!sample.available || now - sample.received_ns > safety_config_.feedback_timeout_ns) {
        state_position_[i] = state_velocity_[i] = state_effort_[i] = nan;
      }
    }
  }
  return Return::OK;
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
  if (read_only_) {return Return::OK;}
  if (physical_) {return write_physical();}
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

bool HexapodSystemHardware::disable_physical_motors()
{
  if (!physical_active_) {return true;}
  physical_stopping_ = true;
  const auto requested_at = monotonic_now_ns();
  bool success = motor_manager_ && motor_manager_->is_open();
  if (success) {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      std::string error;
      if (!motor_manager_->disable_motor(i, &error)) {
        RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Disable transmit failed for %s: %s",
          kExpectedJoints[i], error.c_str());
        success = false;
      }
    }
  }
  bool confirmed = false;
  if (success) {
    const auto deadline = requested_at + 150000000;
    while (monotonic_now_ns() < deadline) {
      if (!receive_available_feedback(hexapod_can::CanBus::kLeft) ||
        !receive_available_feedback(hexapod_can::CanBus::kRight)) {break;}
      confirmed = true;
      for (std::size_t i = 0; i < kJointCount; ++i) {
        confirmed = confirmed && safety_inputs_.joints[i].received_ns > requested_at &&
          firmware_states_[i] == motor_can::FirmwareState::Disabled;
      }
      if (confirmed) {break;}
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }
  if (!confirmed) {
    RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Motor disable was not confirmed by fresh firmware feedback");
  }
  physical_stopping_ = false;
  if (success && confirmed) {
    physical_active_ = motors_enabled_ = false;
  }
  return success && confirmed;
}

Return HexapodSystemHardware::physical_failure(const char * reason)
{
  physical_fault_ = true;
  RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Physical motor fault: %s", reason);
  (void)disable_physical_motors();
  return Return::ERROR;
}

Return HexapodSystemHardware::write_physical()
{
  if (physical_fault_) {return Return::ERROR;}
  if (!physical_active_) {return Return::OK;}
  if (!motor_manager_->is_open()) {return physical_failure("CAN interfaces closed");}

  const auto now = monotonic_now_ns();
  bool drive_requested = false;
  bool feedback_ready = true;
  auto & command = safety_inputs_.command;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    command.value.joints[i] = {command_position_[i], command_velocity_[i], command_effort_[i],
      command_kp_[i], command_kd_[i]};
    drive_requested = drive_requested || command_kp_[i] != 0.0 || command_kd_[i] != 0.0 ||
      command_effort_[i] != 0.0;
    const auto & sample = safety_inputs_.joints[i];
    feedback_ready = feedback_ready && sample.available &&
      now - sample.received_ns <= safety_config_.feedback_timeout_ns;
  }
  // MotorCommandController writes zero gains and effort on a stop or timeout.
  if ((motors_enabled_ || enable_requested_ns_ > 0) && !drive_requested) {
    return physical_failure("Motor command stopped or expired");
  }
  if (!motors_enabled_ && enable_requested_ns_ == 0 && drive_requested && feedback_ready) {
    command.available = true;
    command.received_ns = now;
    if (!safety_->arm(safety_inputs_, now)) {
      return physical_failure(hexapod_safety::fault_name(safety_->evaluate(safety_inputs_, now).violation.fault));
    }
    enable_requested_ns_ = now;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (!motor_manager_->enable_motor(i)) {return physical_failure("Motor enable transmit failed");}
    }
    return Return::OK;
  }

  if (enable_requested_ns_ > 0 && !motors_enabled_) {
    bool confirmed = feedback_ready;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      confirmed = confirmed && safety_inputs_.joints[i].received_ns > enable_requested_ns_ &&
        firmware_states_[i] == motor_can::FirmwareState::Enabled;
    }
    if (confirmed) {
      motors_enabled_ = true;
      ramp_positions_ = state_position_;
      ramp_started_ns_ = now;
    } else if (now - enable_requested_ns_ > 150000000) {
      return physical_failure("Motor enable confirmation timeout or ambiguous firmware state");
    }
  }

  const double phase = ramp_started_ns_ > 0 ?
    std::clamp((now - ramp_started_ns_) * 1e-9, 0.0, 1.0) : 0.0;
  const double activation = phase * phase * (3.0 - 2.0 * phase);
  if (motors_enabled_) {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      auto & joint = command.value.joints[i];
      joint.position = ramp_positions_[i] + activation * (joint.position - ramp_positions_[i]);
      joint.velocity *= activation;
      joint.effort *= activation;
      joint.kp *= activation;
      joint.kd *= activation;
    }
  }

  if (motors_enabled_) {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (firmware_states_[i] != motor_can::FirmwareState::Enabled) {
        return physical_failure("Motor firmware no longer confirms enabled state");
      }
    }
    // The controller watchdog clears the interfaces on expiry; this watchdog
    // checks genuine CAN receive times, joint values and predicted torque.
    command.available = true;
    command.received_ns = now;
    const auto checked = safety_->evaluate(safety_inputs_, now);
    if (checked.disable_requested) {
      return physical_failure(hexapod_safety::fault_name(checked.violation.fault));
    }
  }

  for (std::size_t i = 0; i < kJointCount; ++i) {
    const auto & c = *motor_manager_->config().motor(i)->calibration;
    const auto & joint = command.value.joints[i];
    hexapod_can::MotorCommand packet;
    packet.position = static_cast<float>(c.motor_zero_rad);
    if (motors_enabled_) {
      packet.position = static_cast<float>(c.motor_zero_rad + c.direction * joint.position);
      packet.velocity = static_cast<float>(c.direction * joint.velocity);
      packet.torque = static_cast<float>(c.direction * joint.effort);
      packet.kp = static_cast<float>(joint.kp);
      packet.kd = static_cast<float>(joint.kd);
    }
    // Before the first enable these zero-gain frames solicit feedback from
    // disabled DM motors after the previous sender has been stopped.
    if (!motor_manager_->send_command(i, packet)) {
      return physical_failure("Motor command transmit failed");
    }
  }
  return Return::OK;
}

bool HexapodSystemHardware::receive_available_feedback(hexapod_can::CanBus bus)
{
  for (std::size_t count = 0; count < kMaxFeedbackFramesPerBusPerRead; ++count) {
    const auto result = motor_manager_->receive_feedback(bus, std::chrono::milliseconds{0});
    if ((physical_ || read_only_) && result.local_sender) {continue;}
    switch (result.status) {
      case hexapod_can::FeedbackStatus::kFeedback:
        if (result.motor_index >= kJointCount) {
          RCLCPP_ERROR(
            rclcpp::get_logger(kLoggerName),
            "Decoded feedback motor index is outside the 18-joint range");
          return false;
        }
        if (physical_ || read_only_) {
          const auto i = result.motor_index;
          const auto & config = *motor_manager_->config().motor(i);
          const auto age = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now() - result.received_at).count();
          if (age < 0 || age > safety_config_.feedback_timeout_ns) {continue;}
          firmware_states_[i] = motor_can::firmware_state(
            config.command_id, result.feedback.status_and_id, config.status_nibble_only);
          if (physical_ && !physical_stopping_ && firmware_states_[i] == motor_can::FirmwareState::Fault) {
            RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Firmware fault from %s", kExpectedJoints[i]);
            return false;
          }
          const int direction = raw_observe_ ? 1 : config.calibration->direction;
          const double zero = raw_observe_ ? 0.0 : config.calibration->motor_zero_rad;
          state_position_[i] = direction * (result.feedback.position - zero);
          state_velocity_[i] = direction * result.feedback.velocity;
          state_effort_[i] = direction * result.feedback.torque;
          safety_inputs_.joints[i] = {state_position_[i], state_velocity_[i], state_effort_[i],
            monotonic_now_ns() - age, true};
        } else {
          state_position_[result.motor_index] = result.feedback.position;
          state_velocity_[result.motor_index] = result.feedback.velocity;
          state_effort_[result.motor_index] = result.feedback.torque;
        }
        break;
      case hexapod_can::FeedbackStatus::kTimeout:
        return true;
      case hexapod_can::FeedbackStatus::kUnknownId:
      case hexapod_can::FeedbackStatus::kDecodeError:
        RCLCPP_WARN(
          rclcpp::get_logger(kLoggerName),
          "Ignored CAN feedback frame: %s",
          result.error.c_str());
        break;
      case hexapod_can::FeedbackStatus::kTransportError:
        RCLCPP_ERROR(
          rclcpp::get_logger(kLoggerName),
          "CAN receive failed: %s",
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
