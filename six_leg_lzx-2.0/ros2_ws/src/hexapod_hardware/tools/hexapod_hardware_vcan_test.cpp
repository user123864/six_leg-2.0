#include "hexapod_hardware/hexapod_system_hardware.h"

#include <hardware_interface/hardware_info.hpp>
#include <hexapod_can/can_frame.h>
#include <hexapod_can/socket_can_interface.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

namespace {

using namespace std::chrono_literals;

constexpr std::array<const char *, 18> kJointNames{
  "lf_coxa_joint", "lf_femur_joint", "lf_tibia_joint",
  "lm_coxa_joint", "lm_femur_joint", "lm_tibia_joint",
  "lr_coxa_joint", "lr_femur_joint", "lr_tibia_joint",
  "rf_coxa_joint", "rf_femur_joint", "rf_tibia_joint",
  "rm_coxa_joint", "rm_femur_joint", "rm_tibia_joint",
  "rr_coxa_joint", "rr_femur_joint", "rr_tibia_joint"};

constexpr std::array<std::uint16_t, 9> kBusCommandIds{
  0x11, 0x12, 0x13, 0x21, 0x22, 0x23, 0x31, 0x32, 0x33};

hardware_interface::InterfaceInfo interface(const std::string & name)
{
  hardware_interface::InterfaceInfo info;
  info.name = name;
  return info;
}

hardware_interface::HardwareInfo make_info(
  const std::string & config,
  const std::string & left_interface,
  const std::string & right_interface)
{
  hardware_interface::HardwareInfo info;
  info.name = "HexapodSystem";
  info.type = "system";
  info.hardware_class_type = "hexapod_hardware/HexapodSystemHardware";
  info.hardware_parameters["dry_run"] = "false";
  info.hardware_parameters["motor_config"] = config;
  info.hardware_parameters["left_can_interface"] = left_interface;
  info.hardware_parameters["right_can_interface"] = right_interface;

  for (const auto * joint_name : kJointNames) {
    hardware_interface::ComponentInfo joint;
    joint.name = joint_name;
    joint.type = "joint";
    joint.command_interfaces = {
      interface("position"), interface("velocity"), interface("effort"),
      interface("kp"), interface("kd")};
    joint.state_interfaces = {
      interface("position"), interface("velocity"), interface("effort")};
    info.joints.push_back(joint);
  }
  return info;
}

bool open_peer(
  hexapod_can::SocketCanInterface & peer,
  const std::string & interface_name,
  const char * label)
{
  std::string error;
  if (peer.open(interface_name, &error)) {
    return true;
  }
  std::cerr << label << " failed to open: " << error << '\n';
  return false;
}

bool receive_frames(
  const hexapod_can::SocketCanInterface & peer,
  std::size_t count,
  std::vector<hexapod_can::CanFrame> & output,
  const char * label)
{
  output.clear();
  for (std::size_t index = 0; index < count; ++index) {
    const auto received = peer.receive(200ms);
    if (received.status != hexapod_can::ReceiveStatus::kFrame) {
      std::cerr << label << " did not receive frame " << index << '\n';
      if (!received.error.empty()) {
        std::cerr << received.error << '\n';
      }
      return false;
    }
    output.push_back(received.frame);
  }
  return true;
}

bool lifecycle_frames_match(
  const std::vector<hexapod_can::CanFrame> & frames,
  std::uint8_t command,
  const char * label)
{
  if (frames.size() != kBusCommandIds.size()) {
    return false;
  }
  for (std::size_t index = 0; index < frames.size(); ++index) {
    if (frames[index].id != kBusCommandIds[index] || frames[index].dlc != 8 ||
      frames[index].data[7] != command)
    {
      std::cerr << label << " lifecycle frame mismatch at index " << index << '\n';
      return false;
    }
  }
  return true;
}

bool first_command_matches(const std::vector<hexapod_can::CanFrame> & frames)
{
  const std::array<std::uint8_t, 8> expected{
    0x7F, 0xFF, 0x7F, 0xF3, 0x33, 0x33, 0x37, 0xFF};
  return frames.size() == kBusCommandIds.size() &&
         frames.front().id == 0x11 &&
         frames.front().dlc == 8 &&
         frames.front().data == expected;
}

bool inject_max_feedback(
  const hexapod_can::SocketCanInterface & peer,
  std::uint16_t feedback_id,
  const char * label)
{
  hexapod_can::CanFrame frame;
  frame.id = feedback_id;
  frame.dlc = 8;
  frame.data = {0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00};
  std::string error;
  if (peer.send(frame, &error)) {
    return true;
  }
  std::cerr << label << " failed to inject feedback: " << error << '\n';
  return false;
}

bool feedback_is_max(
  const std::vector<hardware_interface::StateInterface> & states,
  std::size_t motor_index)
{
  const auto base = motor_index * 3;
  return std::fabs(states[base].get_value() - 12.5) < 1.0e-5 &&
         std::fabs(states[base + 1].get_value() - 30.0) < 1.0e-5 &&
         std::fabs(states[base + 2].get_value() - 10.0) < 1.0e-5;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2 && argc != 4) {
    std::cerr <<
      "Usage: hexapod_hardware_vcan_test MOTORS_YAML [left_vcan right_vcan]\n";
    return 2;
  }
  const std::string left_name = argc == 4 ? argv[2] : "vcan0";
  const std::string right_name = argc == 4 ? argv[3] : "vcan1";

  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  const rclcpp_lifecycle::State previous_state;
  hexapod_hardware::HexapodSystemHardware hardware;
  if (hardware.on_init(make_info(argv[1], left_name, right_name)) !=
    CallbackReturn::SUCCESS)
  {
    return 1;
  }

  auto states = hardware.export_state_interfaces();
  auto commands = hardware.export_command_interfaces();
  if (states.size() != 54 || commands.size() != 90 ||
    hardware.on_configure(previous_state) != CallbackReturn::SUCCESS)
  {
    return 1;
  }

  hexapod_can::SocketCanInterface left_peer;
  hexapod_can::SocketCanInterface right_peer;
  if (!open_peer(left_peer, left_name, "left peer") ||
    !open_peer(right_peer, right_name, "right peer"))
  {
    return 1;
  }

  if (hardware.on_activate(previous_state) != CallbackReturn::SUCCESS) {
    return 1;
  }
  std::vector<hexapod_can::CanFrame> left_frames;
  std::vector<hexapod_can::CanFrame> right_frames;
  if (!receive_frames(left_peer, 9, left_frames, "left enable") ||
    !receive_frames(right_peer, 9, right_frames, "right enable") ||
    !lifecycle_frames_match(left_frames, 0xFC, "left enable") ||
    !lifecycle_frames_match(right_frames, 0xFC, "right enable"))
  {
    return 1;
  }

  commands[3].set_value(100.0);
  commands[4].set_value(1.0);
  commands[9 * 5 + 3].set_value(100.0);
  commands[9 * 5 + 4].set_value(1.0);
  if (hardware.write(rclcpp::Time(0, 0), rclcpp::Duration(0, 2000000)) !=
    hardware_interface::return_type::OK)
  {
    return 1;
  }
  if (!receive_frames(left_peer, 9, left_frames, "left command") ||
    !receive_frames(right_peer, 9, right_frames, "right command") ||
    !first_command_matches(left_frames) || !first_command_matches(right_frames))
  {
    std::cerr << "Hardware command frames did not match the expected MIT payload\n";
    return 1;
  }

  if (!inject_max_feedback(left_peer, 0x16, "left peer") ||
    !inject_max_feedback(right_peer, 0x16, "right peer") ||
    hardware.read(rclcpp::Time(0, 0), rclcpp::Duration(0, 2000000)) !=
    hardware_interface::return_type::OK ||
    !feedback_is_max(states, 0) || !feedback_is_max(states, 9))
  {
    std::cerr << "Hardware feedback did not reach the expected joint states\n";
    return 1;
  }

  if (hardware.on_deactivate(previous_state) != CallbackReturn::SUCCESS ||
    !receive_frames(left_peer, 9, left_frames, "left disable") ||
    !receive_frames(right_peer, 9, right_frames, "right disable") ||
    !lifecycle_frames_match(left_frames, 0xFD, "left disable") ||
    !lifecycle_frames_match(right_frames, 0xFD, "right disable"))
  {
    return 1;
  }
  if (hardware.on_cleanup(previous_state) != CallbackReturn::SUCCESS) {
    return 1;
  }

  std::cout << "hexapod_hardware vcan bridge passed: enable, 18 commands, "
            << "dual-bus routing, feedback, and disable are correct.\n";
  return 0;
}
