#pragma once
#include <linux/can.h>

#include <optional>
#include <ostream>
#include <string>

#include "robostack_blackbox/time_window_buffer.hpp"
namespace robostack::blackbox {
struct Frame {
  Ns realtime;
  canfd_frame raw;
};
/// Validate EMCY length, ID and nonzero protocol error code.
bool is_fault(const canfd_frame& frame);
/// Preserve raw bytes even for malformed frames.
void write_frame(std::ostream& out, const Frame& frame);
class CanSniffer {
 public:
  /// Bind a receive-only nonblocking CAN FD socket.
  explicit CanSniffer(const std::string& name);
  ~CanSniffer();
  CanSniffer(const CanSniffer&) = delete;
  CanSniffer& operator=(const CanSniffer&) = delete;
  CanSniffer(CanSniffer&& other) noexcept;
  CanSniffer& operator=(CanSniffer&& other) noexcept;
  /// Retrieve one kernel-stamped datagram, or nothing on EAGAIN.
  std::optional<Frame> read();

 private:
  int fd_ = -1;
};
}  // namespace robostack::blackbox
