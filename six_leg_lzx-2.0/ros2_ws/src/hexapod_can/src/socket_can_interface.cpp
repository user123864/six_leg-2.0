#include "hexapod_can/socket_can_interface.h"

#include <cerrno>
#include <climits>
#include <cstring>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>

namespace hexapod_can {
namespace {

void set_error(std::string * output, const std::string & message)
{
  if (output != nullptr) {
    *output = message;
  }
}

std::string system_error(const std::string & operation)
{
  return operation + ": " + std::strerror(errno);
}

ReceiveResult receive_error(const std::string & message)
{
  ReceiveResult result;
  result.status = ReceiveStatus::kError;
  result.error = message;
  return result;
}

}  // namespace

bool is_valid_standard_data_frame(const CanFrame & frame) noexcept
{
  return frame.id <= CAN_SFF_MASK && frame.dlc <= CAN_MAX_DLEN;
}

SocketCanInterface::~SocketCanInterface()
{
  close();
}

bool SocketCanInterface::open(
  const std::string & interface_name,
  std::string * error)
{
  if (is_open()) {
    set_error(error, "SocketCAN interface is already open on " + interface_name_);
    return false;
  }
  if (interface_name.empty()) {
    set_error(error, "SocketCAN interface name must not be empty");
    return false;
  }
  if (interface_name.size() >= IFNAMSIZ) {
    set_error(error, "SocketCAN interface name is too long: " + interface_name);
    return false;
  }

  const int socket_fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_fd < 0) {
    set_error(error, system_error("Failed to create CAN RAW socket"));
    return false;
  }
  const int enable_timestamp = 1;
  if (::setsockopt(socket_fd, SOL_SOCKET, SO_TIMESTAMPNS, &enable_timestamp,
      sizeof(enable_timestamp)) < 0)
  {
    const auto message = system_error("Failed to enable CAN receive timestamps");
    ::close(socket_fd);
    set_error(error, message);
    return false;
  }

  struct ifreq interface_request {};
  std::memcpy(
    interface_request.ifr_name,
    interface_name.c_str(),
    interface_name.size() + 1U);
  if (::ioctl(socket_fd, SIOCGIFINDEX, &interface_request) < 0) {
    const auto message = system_error(
      "Failed to get interface index for " + interface_name);
    ::close(socket_fd);
    set_error(error, message);
    return false;
  }

  struct sockaddr_can address {};
  address.can_family = AF_CAN;
  address.can_ifindex = interface_request.ifr_ifindex;
  if (::bind(
      socket_fd,
      reinterpret_cast<struct sockaddr *>(&address),
      sizeof(address)) < 0)
  {
    const auto message = system_error("Failed to bind to " + interface_name);
    ::close(socket_fd);
    set_error(error, message);
    return false;
  }

  socket_fd_ = socket_fd;
  interface_name_ = interface_name;
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

void SocketCanInterface::close() noexcept
{
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
  interface_name_.clear();
}

bool SocketCanInterface::is_open() const noexcept
{
  return socket_fd_ >= 0;
}

const std::string & SocketCanInterface::interface_name() const noexcept
{
  return interface_name_;
}

bool SocketCanInterface::send(const CanFrame & frame, std::string * error) const
{
  if (!is_valid_standard_data_frame(frame)) {
    set_error(error, "CAN frame must use an 11-bit ID and DLC no greater than 8");
    return false;
  }
  if (!is_open()) {
    set_error(error, "SocketCAN interface is not open");
    return false;
  }

  struct can_frame linux_frame {};
  linux_frame.can_id = frame.id;
  linux_frame.can_dlc = frame.dlc;
  std::copy_n(frame.data.begin(), frame.dlc, linux_frame.data);

  ssize_t written = -1;
  do {
    written = ::send(socket_fd_, &linux_frame, sizeof(linux_frame), MSG_DONTWAIT);
  } while (written < 0 && errno == EINTR);

  if (written < 0) {
    set_error(error, system_error("Failed to send CAN frame on " + interface_name_));
    return false;
  }
  if (written != static_cast<ssize_t>(sizeof(linux_frame))) {
    set_error(error, "Incomplete CAN frame write on " + interface_name_);
    return false;
  }

  if (error != nullptr) {
    error->clear();
  }
  return true;
}

ReceiveResult SocketCanInterface::receive(std::chrono::milliseconds timeout) const
{
  if (!is_open()) {
    return receive_error("SocketCAN interface is not open");
  }
  if (timeout.count() < 0 || timeout.count() > INT_MAX) {
    return receive_error("SocketCAN receive timeout is outside the supported range");
  }

  struct pollfd descriptor {};
  descriptor.fd = socket_fd_;
  descriptor.events = POLLIN;

  int poll_result = -1;
  do {
    poll_result = ::poll(&descriptor, 1, static_cast<int>(timeout.count()));
  } while (poll_result < 0 && errno == EINTR);

  if (poll_result < 0) {
    return receive_error(system_error("SocketCAN poll failed on " + interface_name_));
  }
  if (poll_result == 0) {
    ReceiveResult result;
    result.status = ReceiveStatus::kTimeout;
    return result;
  }
  if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
    return receive_error("SocketCAN poll reported an interface error on " + interface_name_);
  }
  if ((descriptor.revents & POLLIN) == 0) {
    return receive_error("SocketCAN poll returned without readable data on " + interface_name_);
  }

  struct can_frame linux_frame {};
  struct iovec payload {&linux_frame, sizeof(linux_frame)};
  alignas(struct cmsghdr) char diagnostics[CMSG_SPACE(sizeof(struct timespec))]{};
  struct msghdr message {};
  message.msg_iov = &payload;
  message.msg_iovlen = 1;
  message.msg_control = diagnostics;
  message.msg_controllen = sizeof(diagnostics);
  ssize_t received = -1;
  do {
    received = ::recvmsg(socket_fd_, &message, MSG_DONTWAIT);
  } while (received < 0 && errno == EINTR);

  if (received < 0) {
    return receive_error(system_error("Failed to receive CAN frame on " + interface_name_));
  }
  if (received != static_cast<ssize_t>(sizeof(linux_frame))) {
    return receive_error("Incomplete CAN frame read on " + interface_name_);
  }
  if ((linux_frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0) {
    return receive_error("Received frame is not a standard CAN data frame");
  }
  if (linux_frame.can_dlc > CAN_MAX_DLEN) {
    return receive_error("Received CAN frame has an invalid DLC");
  }

  ReceiveResult result;
  result.status = ReceiveStatus::kFrame;
  result.local_sender = (message.msg_flags & MSG_DONTROUTE) != 0;
  for (auto * header = CMSG_FIRSTHDR(&message); header != nullptr;
    header = CMSG_NXTHDR(&message, header))
  {
    if (header->cmsg_level == SOL_SOCKET && header->cmsg_type == SCM_TIMESTAMPNS &&
      header->cmsg_len >= CMSG_LEN(sizeof(struct timespec)))
    {
      struct timespec timestamp {};
      std::memcpy(&timestamp, CMSG_DATA(header), sizeof(timestamp));
      result.received_at = std::chrono::system_clock::time_point{} +
        std::chrono::seconds(timestamp.tv_sec) + std::chrono::nanoseconds(timestamp.tv_nsec);
      break;
    }
  }
  result.frame.id = static_cast<std::uint16_t>(linux_frame.can_id & CAN_SFF_MASK);
  result.frame.dlc = linux_frame.can_dlc;
  std::copy_n(linux_frame.data, linux_frame.can_dlc, result.frame.data.begin());
  return result;
}

}  // namespace hexapod_can
