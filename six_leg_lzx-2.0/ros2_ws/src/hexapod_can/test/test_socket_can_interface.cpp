#include "hexapod_can/socket_can_interface.h"

#include <chrono>
#include <iostream>
#include <string>

namespace {

int check(bool condition, const char * message)
{
  if (condition) {
    return 0;
  }
  std::cerr << "FAILED: " << message << '\n';
  return 1;
}

}  // namespace

int main()
{
  int failures = 0;

  hexapod_can::CanFrame frame;
  frame.id = 0x7FF;
  frame.dlc = 8;
  failures += check(
    hexapod_can::is_valid_standard_data_frame(frame),
    "largest standard CAN frame must be valid");

  frame.id = 0x800;
  failures += check(
    !hexapod_can::is_valid_standard_data_frame(frame),
    "extended CAN ID must be rejected");
  frame.id = 0x123;
  frame.dlc = 9;
  failures += check(
    !hexapod_can::is_valid_standard_data_frame(frame),
    "DLC greater than 8 must be rejected");

  hexapod_can::SocketCanInterface interface;
  failures += check(!interface.is_open(), "new interface must be closed");
  failures += check(interface.interface_name().empty(), "closed interface name must be empty");

  std::string error;
  failures += check(!interface.open("", &error), "empty interface name must fail");
  failures += check(!error.empty(), "open failure must explain the error");

  frame.id = 0x123;
  frame.dlc = 8;
  error.clear();
  failures += check(!interface.send(frame, &error), "send on closed interface must fail");
  failures += check(!error.empty(), "send failure must explain the error");

  const auto receive_result = interface.receive(std::chrono::milliseconds{0});
  failures += check(
    receive_result.status == hexapod_can::ReceiveStatus::kError,
    "receive on closed interface must return an error");
  failures += check(!receive_result.error.empty(), "receive error must be described");

  interface.close();
  failures += check(!interface.is_open(), "repeated close must be safe");

  if (failures == 0) {
    std::cout << "socket_can_interface tests passed\n";
  }
  return failures == 0 ? 0 : 1;
}
