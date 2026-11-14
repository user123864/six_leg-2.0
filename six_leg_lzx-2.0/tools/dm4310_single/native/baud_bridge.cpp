// SDK 1.1.0 passes an 18-byte packed struct by value. Let C++ implement that ABI.
// The SDK function pointer comes from the already loaded library: no second SDK
// is linked or loaded here, including when the local notify1ms variant is used.
#include "dmcan.h"
#include <cstdint>

static_assert(sizeof(dmcan_channel_can_info_t) == 18, "Unexpected vendor ABI");
using Setter = bool (*)(dmcan_device_handle *, std::uint8_t, dmcan_channel_can_info_t);
extern "C" int dm_baud_bridge_set(
  void * function, void * device, int fd, std::uint32_t nominal,
  std::uint32_t data, float nominal_sp, float data_sp)
{
  if (!function || !device || (fd != 0 && fd != 1) || nominal != 1000000 ||
      nominal_sp <= 0 || nominal_sp >= 1 ||
      (fd && (data == 0 || data_sp <= 0 || data_sp >= 1))) {
    return -1;
  }
  dmcan_channel_can_info_t info{};
  info.channel = 0;
  info.canfd = fd != 0;
  info.can_baudrate = nominal;
  info.canfd_baudrate = data;
  info.can_sp = nominal_sp;
  info.canfd_sp = data_sp;
  return reinterpret_cast<Setter>(function)(
    static_cast<dmcan_device_handle *>(device), 0, info) ? 1 : 0;
}
static bool test_setter(dmcan_device_handle * device, std::uint8_t channel,
                        dmcan_channel_can_info_t info)
{
  return device == reinterpret_cast<dmcan_device_handle *>(0x1234) && channel == 0 &&
    info.channel == 0 && info.canfd && info.can_baudrate == 1000000 &&
    info.canfd_baudrate == 5000000 && info.can_sp == .8f && info.canfd_sp == .75f;
}
extern "C" int dm_baud_bridge_selftest()
{
  return dm_baud_bridge_set(reinterpret_cast<void *>(&test_setter),
    reinterpret_cast<void *>(0x1234), 1, 1000000, 5000000, .8f, .75f);
}
