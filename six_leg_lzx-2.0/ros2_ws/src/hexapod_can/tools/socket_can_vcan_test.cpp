#include "hexapod_can/socket_can_interface.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <string>

namespace {

using namespace std::chrono_literals;

bool open_interface(
  hexapod_can::SocketCanInterface & interface,
  const std::string & interface_name,
  const char * role)
{
  std::string error;
  if (interface.open(interface_name, &error)) {
    return true;
  }
  std::cerr << role << " failed to open " << interface_name << ": " << error << '\n';
  return false;
}

bool frames_equal(
  const hexapod_can::CanFrame & actual,
  const hexapod_can::CanFrame & expected)
{
  return actual.id == expected.id &&
         actual.dlc == expected.dlc &&
         std::equal(
           actual.data.begin(),
           actual.data.begin() + actual.dlc,
           expected.data.begin());
}

bool receive_expected(
  const hexapod_can::SocketCanInterface & receiver,
  const hexapod_can::CanFrame & expected,
  const char * bus_name)
{
  const auto result = receiver.receive(200ms);
  if (result.status == hexapod_can::ReceiveStatus::kTimeout) {
    std::cerr << bus_name << " timed out waiting for its test frame\n";
    return false;
  }
  if (result.status == hexapod_can::ReceiveStatus::kError) {
    std::cerr << bus_name << " receive failed: " << result.error << '\n';
    return false;
  }
  if (!frames_equal(result.frame, expected)) {
    std::cerr << bus_name << " received a frame different from the one sent\n";
    return false;
  }
  return true;
}

bool expect_isolated(
  const hexapod_can::SocketCanInterface & other_bus_receiver,
  const char * bus_name)
{
  const auto result = other_bus_receiver.receive(50ms);
  if (result.status == hexapod_can::ReceiveStatus::kTimeout) {
    return true;
  }
  if (result.status == hexapod_can::ReceiveStatus::kError) {
    std::cerr << bus_name << " isolation check failed: " << result.error << '\n';
  } else {
    std::cerr << bus_name << " received a frame sent on the other bus\n";
  }
  return false;
}

bool send_frame(
  const hexapod_can::SocketCanInterface & sender,
  const hexapod_can::CanFrame & frame,
  const char * bus_name)
{
  std::string error;
  if (sender.send(frame, &error)) {
    return true;
  }
  std::cerr << bus_name << " send failed: " << error << '\n';
  return false;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc == 2 && std::string{argv[1]} == "--help") {
    std::cout << "Usage: socket_can_vcan_test [left_interface right_interface]\n";
    return 0;
  }
  if (argc != 1 && argc != 3) {
    std::cerr << "Usage: socket_can_vcan_test [left_interface right_interface]\n";
    return 2;
  }

  const std::string left_name = argc == 3 ? argv[1] : "vcan0";
  const std::string right_name = argc == 3 ? argv[2] : "vcan1";
  if (left_name == right_name) {
    std::cerr << "Left and right interfaces must be different\n";
    return 2;
  }

  hexapod_can::SocketCanInterface left_sender;
  hexapod_can::SocketCanInterface left_receiver;
  hexapod_can::SocketCanInterface right_sender;
  hexapod_can::SocketCanInterface right_receiver;

  if (!open_interface(left_sender, left_name, "left sender") ||
    !open_interface(left_receiver, left_name, "left receiver") ||
    !open_interface(right_sender, right_name, "right sender") ||
    !open_interface(right_receiver, right_name, "right receiver"))
  {
    std::cerr << "Create and bring up vcan0/vcan1 before running this test.\n";
    return 2;
  }

  hexapod_can::CanFrame left_frame;
  left_frame.id = 0x11;
  left_frame.dlc = 8;
  left_frame.data = {0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17};

  hexapod_can::CanFrame right_frame;
  right_frame.id = 0x31;
  right_frame.dlc = 8;
  right_frame.data = {0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37};

  if (!send_frame(left_sender, left_frame, "left bus") ||
    !receive_expected(left_receiver, left_frame, "left bus") ||
    !expect_isolated(right_receiver, "right bus"))
  {
    return 1;
  }

  if (!send_frame(right_sender, right_frame, "right bus") ||
    !receive_expected(right_receiver, right_frame, "right bus") ||
    !expect_isolated(left_receiver, "left bus"))
  {
    return 1;
  }

  std::cout << "SocketCAN dual-vcan loopback passed: "
            << left_name << " and " << right_name
            << " send, receive, and isolation are correct.\n";
  return 0;
}
