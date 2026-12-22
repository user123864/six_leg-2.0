#ifndef HEXAPOD_CONTROLLERS__MOTOR_COMMAND_CONTROLLER_HPP_
#define HEXAPOD_CONTROLLERS__MOTOR_COMMAND_CONTROLLER_HPP_

#include <controller_interface/controller_interface.hpp>
#include <hexapod_interfaces/msg/motor_command_array.hpp>
#include <hexapod_safety/safety_supervisor.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <std_msgs/msg/bool.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace hexapod_controllers {

constexpr std::size_t kJointCount = hexapod_safety::kJointCount;
constexpr std::size_t kCommandInterfaceCount = 5;

using JointCommandSetpoint = hexapod_safety::JointCommand;
using CommandSetpoint = hexapod_safety::CommandSet;

const std::array<std::string, kJointCount> & canonical_joint_names();

std::vector<std::string> required_command_interface_names();

bool parse_motor_command_array(
  const hexapod_interfaces::msg::MotorCommandArray & message,
  CommandSetpoint & output,
  std::string & error);

class MotorCommandController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  struct BufferedCommand
  {
    CommandSetpoint setpoint{};
    std::int64_t received_nanoseconds = 0;
    bool valid = false;
  };

  bool bind_command_interfaces();
  void write_zero_commands();
  void write_setpoint(const CommandSetpoint & setpoint);

  double command_timeout_sec_ = 0.1;
  std::int64_t command_timeout_nanoseconds_ = 100000000;
  bool physical_interlock_ = false;
  bool bench_mode_ = false;
  std::atomic<bool> estop_latched_{false};
  std::atomic<std::int64_t> last_estop_ok_ns_{0};
  std::atomic<std::int64_t> last_odometry_ok_ns_{0};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_subscription_;
  std::array<std::array<std::size_t, kCommandInterfaceCount>, kJointCount>
    interface_indices_{};
  rclcpp::Subscription<hexapod_interfaces::msg::MotorCommandArray>::SharedPtr
    command_subscription_;
  realtime_tools::RealtimeBuffer<BufferedCommand> command_buffer_;
};

}  // namespace hexapod_controllers

#endif  // HEXAPOD_CONTROLLERS__MOTOR_COMMAND_CONTROLLER_HPP_
