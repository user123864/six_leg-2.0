#pragma once

#include <hardware_interface/system_interface.hpp>
#include <hexapod_safety/safety_supervisor.hpp>

#include <array>
#include <memory>
#include <vector>

namespace hexapod_sim {

class MujocoSystemHardware : public hardware_interface::SystemInterface {
public:
  MujocoSystemHardware();
  ~MujocoSystemHardware() override;
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  struct Simulation;
  std::unique_ptr<Simulation> sim_;
  hexapod_safety::CommandSet command_;
  std::array<double, 18> position_{}, velocity_{}, effort_{};
  bool active_ = false;
  bool started_ = false;
  bool faulted_ = false;
  void copy_state();
  void stop();
  hardware_interface::return_type fail(const char *);
};

}  // namespace hexapod_sim
