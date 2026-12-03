#ifndef ROBOSTACK_MOTOR_SIM_RT_CONFIG_HPP_
#define ROBOSTACK_MOTOR_SIM_RT_CONFIG_HPP_

#include <string_view>

namespace robostack::motor_sim {

/** @brief Optional real-time settings for the simulator thread. */
struct RtConfig {
  bool lock_memory = false;
  int priority = 0;
  int cpu_core = -1;
};

/** @brief Startup failure information. A zero error indicates success. */
struct RtResult {
  const char* operation = nullptr;
  int error = 0;
};

/** @brief Parse an explicitly requested FIFO priority in [1, 99]. */
bool parse_rt_priority(std::string_view text, int& priority) noexcept;

/** @brief Parse a CPU index in [0, online_cpus). */
bool parse_cpu_core(std::string_view text, long online_cpus, int& core) noexcept;

/** @brief Apply affinity, memory locking, and FIFO, in that order. */
RtResult apply_rt_config(const RtConfig& config) noexcept;

}  // namespace robostack::motor_sim

#endif  // ROBOSTACK_MOTOR_SIM_RT_CONFIG_HPP_
