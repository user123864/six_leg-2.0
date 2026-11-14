#include "hexapod_can/motor_can_converter.h"

#include <cstdint>
#include <iomanip>
#include <iostream>

int main()
{
  const auto motor = motor_can::MotorCanConverter::dm4310(0x11);

  // The real-time conversion accepts kp, kd, q, dq and tau in that order.
  const auto frame = motor.encode(
    100.0F,  // kp
    1.0F,    // kd
    0.0F,    // q: rad
    0.0F,    // dq: rad/s
    0.0F);   // tau: N*m

  if (!frame) {
    std::cerr << "Invalid motor command\n";
    return 1;
  }

  std::cout << "CAN ID: 0x" << std::hex << std::uppercase << frame->id
            << "\nDLC: " << std::dec << static_cast<int>(frame->dlc)
            << "\nDATA:";

  for (const std::uint8_t byte : frame->data) {
    std::cout << ' ' << std::hex << std::setw(2) << std::setfill('0')
              << static_cast<int>(byte);
  }
  std::cout << '\n';
  return 0;
}
