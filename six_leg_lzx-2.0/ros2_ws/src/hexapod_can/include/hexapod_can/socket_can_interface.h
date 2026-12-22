#ifndef HEXAPOD_CAN__SOCKET_CAN_INTERFACE_H_
#define HEXAPOD_CAN__SOCKET_CAN_INTERFACE_H_

#include "hexapod_can/can_frame.h"

#include <chrono>
#include <string>

namespace hexapod_can {

enum class ReceiveStatus
{
  kFrame,
  kTimeout,
  kError,
};

struct ReceiveResult
{
  ReceiveStatus status = ReceiveStatus::kError;
  CanFrame frame{};
  std::string error;
  std::chrono::system_clock::time_point received_at{};
  bool local_sender = false;
};

/** Return true only for an 11-bit CAN data frame with at most 8 data bytes. */
[[nodiscard]] bool is_valid_standard_data_frame(const CanFrame & frame) noexcept;

/**
 * Minimal Linux SocketCAN transport.
 *
 * This class only opens an interface and sends/receives standard CAN data
 * frames. It does not create threads, decode motors, log, or depend on ROS 2.
 * send() and receive() may run concurrently after open(); open() and close()
 * must be called when no I/O operation is active.
 */
class SocketCanInterface
{
public:
  SocketCanInterface() = default;
  ~SocketCanInterface();

  SocketCanInterface(const SocketCanInterface &) = delete;
  SocketCanInterface & operator=(const SocketCanInterface &) = delete;
  SocketCanInterface(SocketCanInterface &&) = delete;
  SocketCanInterface & operator=(SocketCanInterface &&) = delete;

  /** Open and bind a Linux CAN RAW socket, for example to can0 or can1. */
  [[nodiscard]] bool open(const std::string & interface_name, std::string * error = nullptr);

  /** Close the bound socket. Safe to call more than once. */
  void close() noexcept;

  [[nodiscard]] bool is_open() const noexcept;
  [[nodiscard]] const std::string & interface_name() const noexcept;

  /** Send exactly one standard CAN data frame. */
  [[nodiscard]] bool send(const CanFrame & frame, std::string * error = nullptr) const;

  /** Wait up to timeout for one standard CAN data frame. */
  [[nodiscard]] ReceiveResult receive(std::chrono::milliseconds timeout) const;

private:
  int socket_fd_ = -1;
  std::string interface_name_;
};

}  // namespace hexapod_can

#endif  // HEXAPOD_CAN__SOCKET_CAN_INTERFACE_H_
