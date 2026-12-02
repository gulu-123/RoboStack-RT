#include "robostack_motor_sim/can_fd_socket.hpp"

#include <fcntl.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <utility>

namespace robostack::motor_sim {
namespace {

bool legal_fd_length(std::uint8_t len) noexcept {
  return len <= 8 || len == 12 || len == 16 || len == 20 || len == 24 || len == 32 || len == 48 ||
         len == 64;
}

}  // namespace

CanFdSocket::~CanFdSocket() noexcept {
  close();
}

CanFdSocket::CanFdSocket(CanFdSocket&& other) noexcept : fd_(std::exchange(other.fd_, -1)) {}

CanFdSocket& CanFdSocket::operator=(CanFdSocket&& other) noexcept {
  if (this != &other) {
    close();
    fd_ = std::exchange(other.fd_, -1);
  }
  return *this;
}

void CanFdSocket::close() noexcept {
  if (fd_ >= 0) {
    const int saved_errno = errno;
    ::close(std::exchange(fd_, -1));
    errno = saved_errno;
  }
}

bool CanFdSocket::open(const std::string& ifname) noexcept {
  if (ifname.empty() || ifname.size() >= IFNAMSIZ || ifname.find('\0') != std::string::npos) {
    errno = EINVAL;
    return false;
  }

  CanFdSocket candidate;
  candidate.fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (candidate.fd_ < 0) {
    return false;
  }
  const int fd = candidate.fd_;
  const int enable = 1;
  const int disable = 0;
  const can_filter filter{protocol::kRpdoCmdCanId, CAN_SFF_MASK};
  if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable, sizeof(enable)) < 0 ||
      ::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &disable, sizeof(disable)) < 0 ||
      ::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0) {
    return false;
  }

  ifreq request{};
  std::memcpy(request.ifr_name, ifname.data(), ifname.size());
  if (::ioctl(fd, SIOCGIFINDEX, &request) < 0) {
    return false;
  }
  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = request.ifr_ifindex;
  if (::bind(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0) {
    return false;
  }
  const int flags = ::fcntl(fd, F_GETFL);
  if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
    return false;
  }
  *this = std::move(candidate);
  return true;
}

IoStatus CanFdSocket::read_frame(canfd_frame& out_frame) noexcept {
  canfd_frame frame{};
  ssize_t count;
  do {
    count = ::read(fd_, &frame, sizeof(frame));
  } while (count < 0 && errno == EINTR);
  if (count < 0) {
    return errno == EAGAIN || errno == EWOULDBLOCK ? IoStatus::kWouldBlock : IoStatus::kError;
  }
  if (count == static_cast<ssize_t>(CAN_MTU) && frame.len <= CAN_MAX_DLEN) {
    frame.flags = 0;
  } else if (count != static_cast<ssize_t>(CANFD_MTU) || frame.len > protocol::kMaxFrameLength) {
    return IoStatus::kError;
  }
  out_frame = frame;
  return IoStatus::kOk;
}

IoStatus CanFdSocket::write_frame(
    std::uint16_t can_id, const std::array<std::uint8_t, protocol::kMaxFrameLength>& payload,
    std::uint8_t len) noexcept {
  if (can_id > CAN_SFF_MASK || !legal_fd_length(len)) {
    return IoStatus::kError;
  }
  canfd_frame frame{};
  frame.can_id = can_id;
  frame.len = len;
  frame.flags = CANFD_FDF;
  std::memcpy(frame.data, payload.data(), len);
  ssize_t count;
  do {
    count = ::write(fd_, &frame, sizeof(frame));
  } while (count < 0 && errno == EINTR);
  if (count == static_cast<ssize_t>(CANFD_MTU)) {
    return IoStatus::kOk;
  }
  if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS)) {
    return IoStatus::kWouldBlock;
  }
  return IoStatus::kError;
}

}  // namespace robostack::motor_sim
