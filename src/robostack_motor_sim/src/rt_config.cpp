#include "robostack_motor_sim/rt_config.hpp"

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <charconv>

namespace robostack::motor_sim {
namespace {

bool parse_in_range(std::string_view text, int lower, long upper, int& output) noexcept {
  if (text.empty()) {
    return false;
  }
  int parsed = 0;
  const auto* end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, parsed);
  if (result.ec != std::errc{} || result.ptr != end || parsed < lower || parsed > upper) {
    return false;
  }
  output = parsed;
  return true;
}

bool valid_cpu(int core, long online) noexcept {
  return core >= 0 && core < online && core < CPU_SETSIZE;
}

}  // namespace

bool parse_rt_priority(std::string_view text, int& priority) noexcept {
  return parse_in_range(text, 1, 99, priority);
}

bool parse_cpu_core(std::string_view text, long online_cpus, int& core) noexcept {
  int parsed = 0;
  if (!parse_in_range(text, 0, CPU_SETSIZE - 1, parsed) || !valid_cpu(parsed, online_cpus)) {
    return false;
  }
  core = parsed;
  return true;
}

RtResult apply_rt_config(const RtConfig& config) noexcept {
  if (config.priority < 0 || config.priority > 99) {
    return {"--rt-prio", EINVAL};
  }
  if (config.cpu_core != -1) {
    if (!valid_cpu(config.cpu_core, ::sysconf(_SC_NPROCESSORS_ONLN))) {
      return {"--cpu-core", EINVAL};
    }
    cpu_set_t mask;
    CPU_ZERO(&mask);
    CPU_SET(config.cpu_core, &mask);
    const int error = ::pthread_setaffinity_np(::pthread_self(), sizeof(mask), &mask);
    if (error != 0) {
      return {"pthread_setaffinity_np", error};
    }
  }
  if (config.lock_memory && ::mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    return {"mlockall", errno};
  }
  if (config.priority != 0) {
    sched_param param{};
    param.sched_priority = config.priority;
    const int error = ::pthread_setschedparam(::pthread_self(), SCHED_FIFO, &param);
    if (error != 0) {
      return {"pthread_setschedparam(SCHED_FIFO)", error};
    }
  }
  return {};
}

}  // namespace robostack::motor_sim
