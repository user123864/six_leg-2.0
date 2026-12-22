#include "hexapod_hardware/hexapod_system_hardware.h"

#include <hardware_interface/hardware_info.hpp>

#include <array>
#include <iostream>
#include <string>

namespace {

constexpr std::array<const char *, 18> kJointNames{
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

int check(bool condition, const char * message)
{
  if (condition) {
    return 0;
  }
  std::cerr << "FAILED: " << message << '\n';
  return 1;
}

hardware_interface::InterfaceInfo interface(const std::string & name)
{
  hardware_interface::InterfaceInfo info;
  info.name = name;
  return info;
}

hardware_interface::HardwareInfo make_valid_info()
{
  hardware_interface::HardwareInfo info;
  info.name = "HexapodSystem";
  info.type = "system";
  info.hardware_class_type = "hexapod_hardware/HexapodSystemHardware";
  info.hardware_parameters["dry_run"] = "true";

  for (const auto * joint_name : kJointNames) {
    hardware_interface::ComponentInfo joint;
    joint.name = joint_name;
    joint.type = "joint";
    joint.command_interfaces = {
      interface("position"),
      interface("velocity"),
      interface("effort"),
      interface("kp"),
      interface("kd")};
    joint.state_interfaces = {
      interface("position"),
      interface("velocity"),
      interface("effort")};
    info.joints.push_back(joint);
  }
  return info;
}

}  // namespace

int main(int argc, char ** argv)
{
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  int failures = 0;
  {
    hexapod_hardware::HexapodSystemHardware hardware;
    const auto result = hardware.on_init(make_valid_info());
    failures += check(result == CallbackReturn::SUCCESS, "valid hardware info must initialize");
    auto state_interfaces = hardware.export_state_interfaces();
    auto command_interfaces = hardware.export_command_interfaces();
    failures += check(
      state_interfaces.size() == 54,
      "18 joints must export 54 state interfaces");
    failures += check(
      command_interfaces.size() == 90,
      "18 joints must export 90 command interfaces");

    command_interfaces[0].set_value(0.25);
    command_interfaces[1].set_value(-0.5);
    command_interfaces[2].set_value(1.25);
    failures += check(
      hardware.write(rclcpp::Time(0, 0), rclcpp::Duration(0, 2000000)) ==
      hardware_interface::return_type::OK,
      "dry-run write must succeed");
    failures += check(
      state_interfaces[0].get_value() == 0.25 &&
      state_interfaces[1].get_value() == -0.5 &&
      state_interfaces[2].get_value() == 1.25,
      "dry-run write must loop position, velocity and effort back to state");
  }

  {
    auto info = make_valid_info();
    info.hardware_parameters["dry_run"] = "false";
    hexapod_hardware::HexapodSystemHardware hardware;
    failures += check(
      hardware.on_init(info) == CallbackReturn::ERROR,
      "non-dry-run mode without virtual CAN parameters must fail");
  }

  {
    auto info = make_valid_info();
    info.hardware_parameters["dry_run"] = "false";
    info.hardware_parameters["motor_config"] = "unused.yaml";
    info.hardware_parameters["left_can_interface"] = "can0";
    info.hardware_parameters["right_can_interface"] = "can1";
    hexapod_hardware::HexapodSystemHardware hardware;
    failures += check(
      hardware.on_init(info) == CallbackReturn::ERROR,
      "true CAN interfaces must be rejected in the default virtual mode");
  }

  if (argc == 2) {
    {
      auto info = make_valid_info();
      info.hardware_parameters["dry_run"] = "false";
      info.hardware_parameters["can_mode"] = "raw_observe";
      info.hardware_parameters["motor_config"] = argv[1];
      info.hardware_parameters["left_can_interface"] = "can0";
      info.hardware_parameters["right_can_interface"] = "can1";
      hexapod_hardware::HexapodSystemHardware hardware;
      failures += check(hardware.on_init(info) == CallbackReturn::SUCCESS,
        "raw passive observation must not require invented calibration");
    }
    for (const char * mode : {"physical", "read_only"}) {
      auto info = make_valid_info();
      info.hardware_parameters["dry_run"] = "false";
      info.hardware_parameters["can_mode"] = mode;
      info.hardware_parameters["motor_config"] = argv[1];
      info.hardware_parameters["left_can_interface"] = "can0";
      info.hardware_parameters["right_can_interface"] = "can1";
      hexapod_hardware::HexapodSystemHardware hardware;
      failures += check(hardware.on_init(info) == CallbackReturn::ERROR,
        "physical profiles require measured calibration for every joint");
    }
  }

  {
    auto info = make_valid_info();
    info.joints[0].name = "wrong_joint";
    hexapod_hardware::HexapodSystemHardware hardware;
    failures += check(
      hardware.on_init(info) == CallbackReturn::ERROR,
      "incorrect canonical joint order must fail");
  }

  {
    auto info = make_valid_info();
    info.joints[0].command_interfaces.pop_back();
    hexapod_hardware::HexapodSystemHardware hardware;
    failures += check(
      hardware.on_init(info) == CallbackReturn::ERROR,
      "missing command interface must fail");
  }

  if (failures == 0) {
    std::cout << "hexapod_system_hardware tests passed\n";
  }
  return failures == 0 ? 0 : 1;
}
