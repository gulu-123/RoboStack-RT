#include "robostack_blackbox/can_sniffer.hpp"

#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <iomanip>
#include <system_error>

#include "robostack_protocol/codec.hpp"
namespace robostack::blackbox {
using namespace robostack::protocol;
bool is_fault(const canfd_frame& f) {
  Emcy msg{};
  return f.can_id == kEmcyCanId && decode_emcy(f.data, f.len, msg) == DecodeStatus::kOk &&
         msg.error_code != ErrorCode::kNone;
}
CanSniffer::~CanSniffer() {
  if (fd_ >= 0)
    ::close(fd_);
}
CanSniffer::CanSniffer(CanSniffer&& other) noexcept : fd_(std::exchange(other.fd_, -1)) {}
CanSniffer& CanSniffer::operator=(CanSniffer&& other) noexcept {
  std::swap(fd_, other.fd_);
  return *this;
}
CanSniffer::CanSniffer(const std::string& name) {
  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = if_nametoindex(name.c_str());
  if (!addr.can_ifindex)
    throw std::runtime_error("No CAN interface: " + name);
  fd_ = ::socket(AF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  const int one = 1;
  if (fd_ < 0 || setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &one, sizeof(one)) ||
      setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMPNS, &one, sizeof(one)) ||
      ::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr))) {
    int err = errno;
    if (fd_ >= 0)
      ::close(fd_);
    throw std::system_error(err, std::generic_category(), "CAN listener");
  }
}
std::optional<Frame> CanSniffer::read() {
  Frame row{};
  alignas(cmsghdr) unsigned char ctrl[CMSG_SPACE(sizeof(timespec))]{};
  iovec part{&row.raw, sizeof(row.raw)};
  msghdr msg{};
  msg.msg_iov = &part;
  msg.msg_iovlen = 1;
  msg.msg_control = ctrl;
  msg.msg_controllen = sizeof(ctrl);
  auto count = recvmsg(fd_, &msg, 0);
  if (count < 0) {
    if (errno == EAGAIN || errno == EINTR)
      return {};
    throw std::system_error(errno, std::generic_category(), "recvmsg");
  }
  if (count != CANFD_MTU || row.raw.len > 64)
    return {};
  for (auto* c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
    if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS &&
        c->cmsg_len >= CMSG_LEN(sizeof(timespec))) {
      timespec ts{};
      std::memcpy(&ts, CMSG_DATA(c), sizeof(ts));
      row.realtime = ts.tv_sec * kSecond + ts.tv_nsec;
      return row;
    }
  }
  throw std::runtime_error("Missing kernel timestamp");
}
void write_frame(std::ostream& out, const Frame& frame) {
  const auto& f = frame.raw;
  unsigned dlc = f.len;
  if (f.len > 8) {
    dlc = 9;
    for (int n : {12, 16, 20, 24, 32, 48})
      if (f.len > n)
        ++dlc;
  }
  out << frame.realtime << ",0x" << std::hex << std::setw(3) << std::setfill('0') << f.can_id
      << std::dec << ',' << dlc << ',' << std::hex;
  for (unsigned i = 0; i < f.len; ++i)
    out << std::setw(2) << unsigned(f.data[i]);
  out << std::dec << ',';
  RpdoCmd cmd{};
  TpdoFb fb{};
  Emcy e{};
  Heartbeat h{};
  if (f.can_id == kRpdoCmdCanId && decode_rpdo_cmd(f.data, f.len, cmd) == DecodeStatus::kOk)
    out << "RPDO," << cmd.seq << ',' << cmd.left_vel_cmd << ',' << cmd.right_vel_cmd << ',';
  else if (f.can_id == kTpdoFbCanId && decode_tpdo_fb(f.data, f.len, fb) == DecodeStatus::kOk)
    out << "TPDO," << fb.seq << ',' << fb.left_vel << ',' << fb.right_vel << ',';
  else if (f.can_id == kEmcyCanId && decode_emcy(f.data, f.len, e) == DecodeStatus::kOk)
    out << "EMCY,,,," << static_cast<unsigned>(e.error_code);
  else if (f.can_id == kHeartbeatCanId && decode_heartbeat(f.data, f.len, h) == DecodeStatus::kOk)
    out << "HEARTBEAT,,,,";
  else
    out << "UNPARSED,,,,";
  out << '\n';
}
}  // namespace robostack::blackbox
