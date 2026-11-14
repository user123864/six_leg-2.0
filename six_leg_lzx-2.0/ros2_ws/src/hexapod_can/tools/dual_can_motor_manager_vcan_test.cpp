#include "hexapod_can/dual_can_motor_manager.h"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string>

namespace {

using namespace std::chrono_literals;

bool same_frame(
  const hexapod_can::CanFrame & actual,
  const hexapod_can::CanFrame & expected)
{
  return actual.id == expected.id &&
         actual.dlc == expected.dlc &&
         actual.data == expected.data;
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
  std::cerr << label << " failed to open " << interface_name << ": " << error << '\n';
  return false;
}

bool receive_expected_frame(
  const hexapod_can::SocketCanInterface & peer,
  const hexapod_can::CanFrame & expected,
  const char * label)
{
  const auto result = peer.receive(200ms);
  if (result.status == hexapod_can::ReceiveStatus::kTimeout) {
    std::cerr << label << " timed out waiting for a CAN frame\n";
    return false;
  }
  if (result.status == hexapod_can::ReceiveStatus::kError) {
    std::cerr << label << " receive failed: " << result.error << '\n';
    return false;
  }
  if (!same_frame(result.frame, expected)) {
    std::cerr << label << " received an unexpected CAN frame\n";
    return false;
  }
  return true;
}

bool expect_peer_timeout(
  const hexapod_can::SocketCanInterface & peer,
  const char * label)
{
  const auto result = peer.receive(50ms);
  if (result.status == hexapod_can::ReceiveStatus::kTimeout) {
    return true;
  }
  if (result.status == hexapod_can::ReceiveStatus::kError) {
    std::cerr << label << " isolation check failed: " << result.error << '\n';
  } else {
    std::cerr << label << " received a command from the other bus\n";
  }
  return false;
}

bool send_feedback(
  const hexapod_can::SocketCanInterface & peer,
  const hexapod_can::CanFrame & frame,
  const char * label)
{
  std::string error;
  if (peer.send(frame, &error)) {
    return true;
  }
  std::cerr << label << " failed to inject feedback: " << error << '\n';
  return false;
}

bool feedback_matches(
  const hexapod_can::JointFeedbackResult & result,
  std::size_t expected_index,
  const char * label)
{
  if (result.status != hexapod_can::FeedbackStatus::kFeedback) {
    std::cerr << label << " feedback failed: " << result.error << '\n';
    return false;
  }
  if (result.motor_index != expected_index) {
    std::cerr << label << " feedback mapped to the wrong motor index\n";
    return false;
  }

  constexpr float position_tolerance = 25.0F / 65535.0F;
  constexpr float velocity_tolerance = 60.0F / 4095.0F;
  constexpr float torque_tolerance = 20.0F / 4095.0F;
  if (std::fabs(result.feedback.position) > position_tolerance ||
    std::fabs(result.feedback.velocity) > velocity_tolerance ||
    std::fabs(result.feedback.torque) > torque_tolerance)
  {
    std::cerr << label << " decoded feedback values are incorrect\n";
    return false;
  }
  return true;
}

bool expect_manager_timeout(
  const hexapod_can::DualCanMotorManager & manager,
  hexapod_can::CanBus bus,
  const char * label)
{
  const auto result = manager.receive_feedback(bus, 50ms);
  if (result.status == hexapod_can::FeedbackStatus::kTimeout) {
    return true;
  }
  std::cerr << label << " received feedback from the other bus\n";
  return false;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc == 2 && std::string{argv[1]} == "--help") {
    std::cout <<
      "Usage: dual_can_motor_manager_vcan_test MOTORS_YAML "
      "[left_interface right_interface]\n";
    return 0;
  }
  if (argc != 2 && argc != 4) {
    std::cerr <<
      "Usage: dual_can_motor_manager_vcan_test MOTORS_YAML "
      "[left_interface right_interface]\n";
    return 2;
  }

  const std::string left_name = argc == 4 ? argv[2] : "vcan0";
  const std::string right_name = argc == 4 ? argv[3] : "vcan1";

  std::string error;
  const auto config = hexapod_can::MotorBusConfig::load_yaml(argv[1], &error);
  if (!config) {
    std::cerr << error << '\n';
    return 2;
  }

  hexapod_can::DualCanMotorManager manager(*config);
  if (!manager.open(left_name, right_name, &error)) {
    std::cerr << "Manager failed to open vcan interfaces: " << error << '\n';
    return 2;
  }

  hexapod_can::SocketCanInterface left_peer;
  hexapod_can::SocketCanInterface right_peer;
  if (!open_peer(left_peer, left_name, "left peer") ||
    !open_peer(right_peer, right_name, "right peer"))
  {
    return 2;
  }

  const hexapod_can::MotorCommand command{100.0F, 1.0F, 0.0F, 0.0F, 0.0F};
  hexapod_can::CanFrame expected_command;
  expected_command.id = 0x11;
  expected_command.dlc = 8;
  expected_command.data = {0x7F, 0xFF, 0x7F, 0xF3, 0x33, 0x33, 0x37, 0xFF};

  if (!manager.send_command(0, command, &error) ||
    !receive_expected_frame(left_peer, expected_command, "left peer") ||
    !expect_peer_timeout(right_peer, "right peer"))
  {
    if (!error.empty()) {
      std::cerr << "Left command failed: " << error << '\n';
    }
    return 1;
  }

  if (!manager.send_command(9, command, &error) ||
    !receive_expected_frame(right_peer, expected_command, "right peer") ||
    !expect_peer_timeout(left_peer, "left peer"))
  {
    if (!error.empty()) {
      std::cerr << "Right command failed: " << error << '\n';
    }
    return 1;
  }

  hexapod_can::CanFrame lifecycle_frame;
  lifecycle_frame.id = 0x11;
  lifecycle_frame.dlc = 8;
  lifecycle_frame.data.fill(0xFF);

  lifecycle_frame.data[7] = 0xFC;
  if (!manager.enable_motor(0, &error) ||
    !receive_expected_frame(left_peer, lifecycle_frame, "left enable") ||
    !expect_peer_timeout(right_peer, "right peer"))
  {
    if (!error.empty()) {
      std::cerr << "Left enable failed: " << error << '\n';
    }
    return 1;
  }

  lifecycle_frame.data[7] = 0xFD;
  if (!manager.disable_motor(9, &error) ||
    !receive_expected_frame(right_peer, lifecycle_frame, "right disable") ||
    !expect_peer_timeout(left_peer, "left peer"))
  {
    if (!error.empty()) {
      std::cerr << "Right disable failed: " << error << '\n';
    }
    return 1;
  }

  lifecycle_frame.data[7] = 0xFE;
  if (!manager.set_zero_position(0, &error) ||
    !receive_expected_frame(left_peer, lifecycle_frame, "left set-zero") ||
    !expect_peer_timeout(right_peer, "right peer"))
  {
    if (!error.empty()) {
      std::cerr << "Left set-zero failed: " << error << '\n';
    }
    return 1;
  }

  hexapod_can::CanFrame feedback;
  feedback.id = 0x16;
  feedback.dlc = 8;
  feedback.data = {0x01, 0x80, 0x00, 0x80, 0x08, 0x00, 0x00, 0x00};

  if (!send_feedback(left_peer, feedback, "left peer")) {
    return 1;
  }
  const auto left_feedback = manager.receive_feedback(hexapod_can::CanBus::kLeft, 200ms);
  if (!feedback_matches(left_feedback, 0, "left bus") ||
    !expect_manager_timeout(manager, hexapod_can::CanBus::kRight, "right bus"))
  {
    return 1;
  }

  if (!send_feedback(right_peer, feedback, "right peer")) {
    return 1;
  }
  const auto right_feedback = manager.receive_feedback(hexapod_can::CanBus::kRight, 200ms);
  if (!feedback_matches(right_feedback, 9, "right bus") ||
    !expect_manager_timeout(manager, hexapod_can::CanBus::kLeft, "left bus"))
  {
    return 1;
  }

  std::cout << "Dual CAN motor manager vcan integration passed: indexes, "
            << "commands, lifecycle frames, feedback, and bus isolation are correct.\n";
  return 0;
}
