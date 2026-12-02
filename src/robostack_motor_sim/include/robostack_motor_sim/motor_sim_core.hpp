#ifndef ROBOSTACK_MOTOR_SIM_MOTOR_SIM_CORE_HPP_
#define ROBOSTACK_MOTOR_SIM_MOTOR_SIM_CORE_HPP_

#include <cstdint>

#include "robostack_protocol/protocol_defs.hpp"

namespace robostack::motor_sim {

/** @brief Fixed-step motor, watchdog and heartbeat configuration. */
struct SimConfig {
  double dt_sec = 0.002;
  double tau_sec = 0.05;
  double max_vel_rad_s = 20.0;
  std::uint32_t watchdog_timeout_ms = 50;
  std::uint32_t heartbeat_period_ms = 50;
};

/** @brief Feedback and optional bus messages for one simulation step. */
struct StepOutput {
  protocol::TpdoFb feedback{};
  bool emit_heartbeat = false;
  protocol::Heartbeat heartbeat{};
  bool emit_emcy = false;
  protocol::Emcy emcy{};
};

/** @brief Deterministic two-wheel simulation driven by caller-provided time. */
class MotorSimCore {
 public:
  /**
   * @brief Initialize both motors at rest in kReady.
   * @param config Configuration. Invalid physics values or a zero heartbeat period use defaults.
   * @param start_ms Monotonic time at process start, in milliseconds.
   */
  explicit MotorSimCore(const SimConfig& config = {}, std::uint64_t start_ms = 0) noexcept;

  /**
   * @brief Decode and apply one receive PDO.
   * @param data Receive payload bytes.
   * @param len Actual receive payload length.
   * @param now_ms Current monotonic time in milliseconds.
   */
  void on_rpdo_frame(const std::uint8_t* data, std::uint8_t len, std::uint64_t now_ms) noexcept;

  /**
   * @brief Check the watchdog and advance physics by one configured step.
   * @param now_ms Current monotonic time in milliseconds.
   * @return Feedback and any scheduled heartbeat or emergency message.
   */
  StepOutput step(std::uint64_t now_ms) noexcept;

 private:
  void stop(protocol::StatusWord state) noexcept;

  SimConfig config_;
  double alpha_;
  std::uint64_t start_ms_;
  std::uint64_t last_heartbeat_ms_;
  std::uint64_t last_valid_cmd_ms_ = 0;
  std::uint32_t seq_ = 0;
  protocol::StatusWord state_ = protocol::StatusWord::kReady;
  double left_target_ = 0.0;
  double right_target_ = 0.0;
  double left_pos_ = 0.0;
  double right_pos_ = 0.0;
  double left_vel_ = 0.0;
  double right_vel_ = 0.0;
  bool crc_latched_ = false;
  bool crc_pending_ = false;
  bool watchdog_pending_ = false;
};

}  // namespace robostack::motor_sim

#endif  // ROBOSTACK_MOTOR_SIM_MOTOR_SIM_CORE_HPP_
