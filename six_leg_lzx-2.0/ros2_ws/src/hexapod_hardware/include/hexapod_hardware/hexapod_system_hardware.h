#ifndef HEXAPOD_HARDWARE__HEXAPOD_SYSTEM_HARDWARE_H_
#define HEXAPOD_HARDWARE__HEXAPOD_SYSTEM_HARDWARE_H_

#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hexapod_can/dual_can_motor_manager.h>
#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace hexapod_hardware {

class HexapodSystemHardware : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;

  CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  static constexpr std::size_t kJointCount = 18;

  void reset_state_to_nan() noexcept;
  void reset_commands_to_zero() noexcept;
  bool receive_available_feedback(hexapod_can::CanBus bus);

  bool dry_run_ = false;
  std::string motor_config_path_;
  std::string left_can_interface_;
  std::string right_can_interface_;
  std::unique_ptr<hexapod_can::DualCanMotorManager> motor_manager_;
  std::array<double, kJointCount> state_position_{};
  std::array<double, kJointCount> state_velocity_{};
  std::array<double, kJointCount> state_effort_{};
  std::array<double, kJointCount> command_position_{};
  std::array<double, kJointCount> command_velocity_{};
  std::array<double, kJointCount> command_effort_{};
  std::array<double, kJointCount> command_kp_{};
  std::array<double, kJointCount> command_kd_{};
};

}  // namespace hexapod_hardware

#endif  // HEXAPOD_HARDWARE__HEXAPOD_SYSTEM_HARDWARE_H_
