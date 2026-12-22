#include "hexapod_controllers/motor_command_controller.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <exception>
#include <iterator>
#include <limits>
#include <string>
#include <utility>

namespace hexapod_controllers {
namespace {

std::int64_t steady_nanoseconds()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool fresh_at(std::int64_t received, std::int64_t now, std::int64_t timeout)
{
  return received > 0 && received <= now && now - received <= timeout;
}

std::int64_t message_stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {return 0;}
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

constexpr std::size_t kInvalidIndex = std::numeric_limits<std::size_t>::max();

const std::array<std::string, kCommandInterfaceCount> kCommandInterfaceNames{
  "position", "velocity", "effort", "kp", "kd"};

bool finite_command(const hexapod_interfaces::msg::MotorCommand & command)
{
  return std::isfinite(command.position) &&
         std::isfinite(command.velocity) &&
         std::isfinite(command.effort) &&
         std::isfinite(command.kp) &&
         std::isfinite(command.kd);
}

}  // namespace

const std::array<std::string, kJointCount> & canonical_joint_names()
{
  static const std::array<std::string, kJointCount> names = [] {
      std::array<std::string, kJointCount> result;
      const auto & canonical = hexapod_safety::joint_names();
      std::copy(canonical.begin(), canonical.end(), result.begin());
      return result;
    }();
  return names;
}

std::vector<std::string> required_command_interface_names()
{
  std::vector<std::string> names;
  names.reserve(kJointCount * kCommandInterfaceCount);
  for (const auto & joint : canonical_joint_names()) {
    for (const auto & interface : kCommandInterfaceNames) {
      names.push_back(joint + "/" + interface);
    }
  }
  return names;
}

bool parse_motor_command_array(
  const hexapod_interfaces::msg::MotorCommandArray & message,
  CommandSetpoint & output,
  std::string & error)
{
  if (message.commands.size() != kJointCount) {
    error = "command must contain exactly 18 joints";
    return false;
  }

  CommandSetpoint parsed;
  std::array<bool, kJointCount> seen{};
  const auto & joint_names = canonical_joint_names();

  for (const auto & command : message.commands) {
    const auto joint = std::find(joint_names.begin(), joint_names.end(), command.joint_name);
    if (joint == joint_names.end()) {
      error = "unknown joint '" + command.joint_name + "'";
      return false;
    }
    const auto index = static_cast<std::size_t>(std::distance(joint_names.begin(), joint));
    if (seen[index]) {
      error = "duplicate joint '" + command.joint_name + "'";
      return false;
    }
    if (!finite_command(command)) {
      error = "non-finite value for joint '" + command.joint_name + "'";
      return false;
    }

    seen[index] = true;
    parsed.joints[index] = JointCommandSetpoint{
      command.position,
      command.velocity,
      command.effort,
      command.kp,
      command.kd};
  }

  const auto violation = hexapod_safety::check_command(parsed);
  if (!violation.ok()) {
    error = std::string(hexapod_safety::fault_name(violation.fault)) +
      " for joint '" + joint_names[violation.joint] + "'";
    return false;
  }

  output = parsed;
  error.clear();
  return true;
}

controller_interface::CallbackReturn MotorCommandController::on_init()
{
  try {
    auto_declare<double>("command_timeout_sec", 0.1);
    auto_declare<bool>("physical_interlock", false);
    auto_declare<std::string>("physical_control_mode", "locomotion");
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to declare parameters: %s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
MotorCommandController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  configuration.names = required_command_interface_names();
  return configuration;
}

controller_interface::InterfaceConfiguration
MotorCommandController::state_interface_configuration() const
{
  return {
    controller_interface::interface_configuration_type::NONE,
    {}};
}

controller_interface::CallbackReturn MotorCommandController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  command_timeout_sec_ = get_node()->get_parameter("command_timeout_sec").as_double();
  if (!std::isfinite(command_timeout_sec_) || command_timeout_sec_ < 1.0e-9 ||
    command_timeout_sec_ >= static_cast<double>(std::numeric_limits<std::int64_t>::max()) / 1.0e9)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "command_timeout_sec must fit a positive int64 nanosecond duration");
    return controller_interface::CallbackReturn::ERROR;
  }
  command_timeout_nanoseconds_ = static_cast<std::int64_t>(command_timeout_sec_ * 1.0e9);
  physical_interlock_ = get_node()->get_parameter("physical_interlock").as_bool();
  const auto mode = get_node()->get_parameter("physical_control_mode").as_string();
  if ((mode != "locomotion" && mode != "bench") || (mode == "bench" && !physical_interlock_)) {
    RCLCPP_ERROR(get_node()->get_logger(), "bench requires physical_interlock; unknown control mode rejected");
    return controller_interface::CallbackReturn::ERROR;
  }
  bench_mode_ = mode == "bench";
  last_estop_ok_ns_.store(0);
  last_odometry_ok_ns_.store(0);
  estop_latched_.store(false);
  estop_subscription_.reset();
  odometry_subscription_.reset();
  if (physical_interlock_) {
    estop_subscription_ = get_node()->create_subscription<std_msgs::msg::Bool>(
      "/hexapod/estop", 1, [this](std_msgs::msg::Bool::ConstSharedPtr message) {
        if (message->data) {estop_latched_.store(true);}
        else {last_estop_ok_ns_.store(steady_nanoseconds());}
      });
    if (!bench_mode_) {
      odometry_subscription_ = get_node()->create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/filtered", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
        const auto stamp = message_stamp_ns(message->header.stamp);
        const auto wall_now = get_node()->now().nanoseconds();
        const auto & q = message->pose.pose.orientation;
        const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        const bool valid = message->header.frame_id == "odom" &&
          message->child_frame_id == "base_link" &&
          fresh_at(stamp, wall_now, command_timeout_nanoseconds_) &&
          std::isfinite(norm) && std::abs(norm - 1.0) <= 1.0e-3 &&
          1.0 - 2.0 * (q.x * q.x + q.y * q.y) / norm >= std::sqrt(0.5);
        last_odometry_ok_ns_.store(valid ? steady_nanoseconds() - (wall_now - stamp) : 0);
      });
    }
  }

  command_buffer_.writeFromNonRT(BufferedCommand{});
  command_subscription_ =
    get_node()->create_subscription<hexapod_interfaces::msg::MotorCommandArray>(
    "~/commands",
    rclcpp::SystemDefaultsQoS(),
    [this](const hexapod_interfaces::msg::MotorCommandArray::SharedPtr message) {
      BufferedCommand buffered;
      std::string error;
      const auto wall_now = get_node()->now().nanoseconds();
      const auto stamp = message_stamp_ns(message->header.stamp);
      if (physical_interlock_ && !fresh_at(stamp, wall_now, command_timeout_nanoseconds_))
      {
        command_buffer_.writeFromNonRT(BufferedCommand{});
        return;
      }
      if (!parse_motor_command_array(*message, buffered.setpoint, error)) {
        command_buffer_.writeFromNonRT(BufferedCommand{});
        RCLCPP_WARN(get_node()->get_logger(), "Rejected motor command: %s", error.c_str());
        return;
      }
      buffered.received_nanoseconds = physical_interlock_ ?
        steady_nanoseconds() - (wall_now - stamp) : wall_now;
      buffered.valid = true;
      command_buffer_.writeFromNonRT(buffered);
    });

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Configured named 18-motor command input with %.3f s timeout",
    command_timeout_sec_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MotorCommandController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!bind_command_interfaces()) {
    return controller_interface::CallbackReturn::ERROR;
  }
  command_buffer_.writeFromNonRT(BufferedCommand{});
  write_zero_commands();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MotorCommandController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  write_zero_commands();
  command_buffer_.writeFromNonRT(BufferedCommand{});
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type MotorCommandController::update(
  const rclcpp::Time & time,
  const rclcpp::Duration & /*period*/)
{
  const auto * buffered = command_buffer_.readFromRT();
  const auto now = physical_interlock_ ? steady_nanoseconds() : time.nanoseconds();
  if (!buffered->valid ||
    now < buffered->received_nanoseconds ||
    now - buffered->received_nanoseconds > command_timeout_nanoseconds_ ||
    (physical_interlock_ && (estop_latched_.load() ||
      !fresh_at(last_estop_ok_ns_.load(), now, command_timeout_nanoseconds_) ||
      (!bench_mode_ && !fresh_at(last_odometry_ok_ns_.load(), now, command_timeout_nanoseconds_)))))
  {
    write_zero_commands();
    return controller_interface::return_type::OK;
  }

  write_setpoint(buffered->setpoint);
  return controller_interface::return_type::OK;
}

bool MotorCommandController::bind_command_interfaces()
{
  for (auto & joint_indices : interface_indices_) {
    joint_indices.fill(kInvalidIndex);
  }

  const auto & joint_names = canonical_joint_names();
  for (std::size_t loaned_index = 0; loaned_index < command_interfaces_.size(); ++loaned_index) {
    const auto & loaned = command_interfaces_[loaned_index];
    const auto joint = std::find(
      joint_names.begin(), joint_names.end(), loaned.get_prefix_name());
    const auto interface = std::find(
      kCommandInterfaceNames.begin(),
      kCommandInterfaceNames.end(),
      loaned.get_interface_name());
    if (joint == joint_names.end() || interface == kCommandInterfaceNames.end()) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Unexpected command interface '%s'",
        loaned.get_name().c_str());
      return false;
    }

    const auto joint_index = static_cast<std::size_t>(
      std::distance(joint_names.begin(), joint));
    const auto interface_index = static_cast<std::size_t>(
      std::distance(kCommandInterfaceNames.begin(), interface));
    if (interface_indices_[joint_index][interface_index] != kInvalidIndex) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Duplicate command interface '%s'",
        loaned.get_name().c_str());
      return false;
    }
    interface_indices_[joint_index][interface_index] = loaned_index;
  }

  for (const auto & joint_indices : interface_indices_) {
    if (std::find(joint_indices.begin(), joint_indices.end(), kInvalidIndex) !=
      joint_indices.end())
    {
      RCLCPP_ERROR(get_node()->get_logger(), "One or more motor command interfaces are missing");
      return false;
    }
  }
  return true;
}

void MotorCommandController::write_zero_commands()
{
  for (auto & interface : command_interfaces_) {
    interface.set_value(0.0);
  }
}

void MotorCommandController::write_setpoint(const CommandSetpoint & setpoint)
{
  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    const auto & command = setpoint.joints[joint];
    command_interfaces_[interface_indices_[joint][0]].set_value(command.position);
    command_interfaces_[interface_indices_[joint][1]].set_value(command.velocity);
    command_interfaces_[interface_indices_[joint][2]].set_value(command.effort);
    command_interfaces_[interface_indices_[joint][3]].set_value(command.kp);
    command_interfaces_[interface_indices_[joint][4]].set_value(command.kd);
  }
}

}  // namespace hexapod_controllers

PLUGINLIB_EXPORT_CLASS(
  hexapod_controllers::MotorCommandController,
  controller_interface::ControllerInterface)
