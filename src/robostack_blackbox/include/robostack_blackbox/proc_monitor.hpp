#pragma once
#include <cstdint>
namespace robostack::blackbox {
struct Metrics {
  double cpu, used, available, rss;
  int pid;
};
class ProcMonitor {
 public:
  /// Zero selects the unique running ros2_control_node automatically.
  explicit ProcMonitor(int pid) : requested_(pid), pid_(pid) {}
  /// Read Linux counters. Negative values indicate unavailable samples.
  Metrics sample();

 private:
  int requested_, pid_;
  std::uint64_t total_ = 0, idle_ = 0;
};
}  // namespace robostack::blackbox
