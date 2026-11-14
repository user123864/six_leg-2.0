#ifndef HEXAPOD_CAN__CAN_FRAME_H_
#define HEXAPOD_CAN__CAN_FRAME_H_

#include <array>
#include <cstdint>

namespace hexapod_can {

/** Hardware-independent representation of one standard CAN data frame. */
struct CanFrame
{
  std::uint16_t id = 0;
  std::uint8_t dlc = 8;
  std::array<std::uint8_t, 8> data{};
};

}  // namespace hexapod_can

#endif  // HEXAPOD_CAN__CAN_FRAME_H_
