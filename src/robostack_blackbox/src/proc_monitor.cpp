#include "robostack_blackbox/proc_monitor.hpp"

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <sstream>
namespace robostack::blackbox {
namespace {
int discover() {
  int found = 0;
  for (const auto& entry : std::filesystem::directory_iterator("/proc")) {
    const auto name = entry.path().filename().string();
    if (name.find_first_not_of("0123456789") != std::string::npos)
      continue;
    std::error_code ec;
    if (std::filesystem::read_symlink(entry.path() / "exe", ec).filename() == "ros2_control_node") {
      if (found)
        return 0;
      found = std::stoi(name);
    }
  }
  return found;
}
}  // namespace
Metrics ProcMonitor::sample() {
  Metrics m{-1, -1, -1, -1, 0};
  std::string word, line;
  std::ifstream stat("/proc/stat");
  std::uint64_t sum = 0, idle = 0, x;
  stat >> word;
  for (int i = 0; i < 8; ++i) {
    if (!(stat >> x))
      return m;
    sum += x;
    if (i == 3 || i == 4)
      idle += x;
  }
  if (total_ && sum > total_ && idle >= idle_ && idle - idle_ <= sum - total_)
    m.cpu = 100. * (sum - total_ - (idle - idle_)) / (sum - total_);
  total_ = sum;
  idle_ = idle;
  std::ifstream mem("/proc/meminfo");
  double total = -1;
  while (std::getline(mem, line)) {
    std::istringstream fields(line);
    if (!(fields >> word >> x))
      continue;
    if (word == "MemTotal:")
      total = x / 1024.;
    if (word == "MemAvailable:")
      m.available = x / 1024.;
  }
  if (total >= 0 && m.available >= 0)
    m.used = total - m.available;
  if (!pid_)
    pid_ = discover();
  std::ifstream proc("/proc/" + std::to_string(pid_) + "/stat");
  if (std::getline(proc, line) && line.rfind(')') != std::string::npos) {
    std::istringstream fields(line.substr(line.rfind(')') + 1));
    for (int i = 3; i < 24; ++i)
      fields >> word;
    long pages;
    if (fields >> pages) {
      m.rss = pages * static_cast<double>(sysconf(_SC_PAGESIZE)) / 1048576.;
      m.pid = pid_;
    }
  } else
    pid_ = requested_;
  return m;
}
}  // namespace robostack::blackbox
