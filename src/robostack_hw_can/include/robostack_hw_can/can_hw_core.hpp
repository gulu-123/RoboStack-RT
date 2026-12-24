#ifndef ROBOSTACK_HW_CAN_CAN_HW_CORE_HPP_
#define ROBOSTACK_HW_CAN_CAN_HW_CORE_HPP_

#include <cstdint>

#include "robostack_protocol/protocol_defs.hpp"

namespace robostack::hw_can {

/** @brief Feedback deadline, heartbeat period and wheel command limit. */
struct HwConfig {
  std::uint32_t watchdog_timeout_ms = 50;
  std::uint32_t heartbeat_period_ms = 50;
  double max_vel_rad_s = 20.0;
  std::uint32_t heartbeat_timeout_ms = 200;
  std::uint32_t max_consecutive_crc_errors = 3;
  std::uint32_t max_seq_stall_frames = 5;
  std::uint32_t recovery_valid_frames = 10;
  double recovery_ramp_rate_rad_s2 = 0.0;
};

/** @brief Driver state used to select the outgoing control word. */
enum class HwState : std::uint8_t { kInactive, kActive, kFault, kRecovering };

/** @brief First fault latched since activation. */
enum class FaultReason : std::uint8_t {
  kNone,
  kFeedbackTimeout,
  kFeedbackCrc,
  kFeedbackStatus,
  kEmcy,
  kFeedbackSeqStall,
  kHeartbeatTimeout,
  kLinkDown,
};

/** @brief Most recent decoded wheel positions and velocities. */
struct WheelFeedback {
  double left_pos;
  double right_pos;
  double left_vel;
  double right_vel;
};

/** @brief One cyclic command and an optional heartbeat. */
struct TxActions {
  protocol::RpdoCmd command{};
  bool emit_heartbeat = false;
  protocol::Heartbeat heartbeat{};
};

/** @brief Socket- and ROS-independent motor command and feedback handling. */
class CanHwCore {
 public:
  /** @brief Create an inactive driver with the supplied limits and timing. */
  explicit CanHwCore(const HwConfig& config = {}) noexcept;

  /**
   * @brief Activate, reset the feedback watchdog, and clear the fault latch.
   * @param now_ms Current monotonic milliseconds.
   * @return Zero-speed Disable command for the startup handshake.
   */
  protocol::RpdoCmd activate(std::uint64_t now_ms) noexcept;

  /** @brief Deactivate and return a zero-speed Disable command. */
  protocol::RpdoCmd deactivate() noexcept;

  /**
   * @brief Decode feedback, emergency, or heartbeat data.
   * @param can_id Standard CAN identifier without flags.
   * @param data Payload bytes.
   * @param len Actual payload length.
   * @param now_ms Current monotonic milliseconds.
   */
  void on_can_frame(std::uint16_t can_id, const std::uint8_t* data, std::uint8_t len,
                    std::uint64_t now_ms) noexcept;

  /**
   * @brief Check feedback freshness and select the next command and heartbeat.
   * @param left_vel_cmd Left wheel target in rad/s.
   * @param right_vel_cmd Right wheel target in rad/s.
   * @param now_ms Current monotonic milliseconds.
   * @return Fixed-size set of outgoing messages.
   */
  TxActions prepare_tx(double left_vel_cmd, double right_vel_cmd, std::uint64_t now_ms) noexcept;

  /** @brief Report a transport failure without refreshing feedback or heartbeat times. */
  void on_link_down(std::uint64_t now_ms) noexcept;

  /** @brief Confirm that the zero-speed recovery Disable reached the socket send queue. */
  void on_recovery_disable_sent() noexcept;

  /** @brief Return the current driver state. */
  HwState state() const noexcept { return state_; }
  /** @brief Return the first latched reason. */
  FaultReason fault_reason() const noexcept { return fault_reason_; }
  /** @brief Return the most recent nonzero emergency. */
  protocol::Emcy last_emcy() const noexcept { return last_emcy_; }
  /** @brief Return the most recent remote heartbeat. */
  protocol::Heartbeat remote_heartbeat() const noexcept { return remote_heartbeat_; }
  /** @brief Return the latest valid wheel feedback. */
  WheelFeedback feedback() const noexcept;

 private:
  void latch_fault(FaultReason reason) noexcept;
  void reset_feedback_tracking() noexcept;
  void enter_active(std::uint64_t now_ms) noexcept;
  void on_feedback(const std::uint8_t* data, std::uint8_t len, std::uint64_t now_ms) noexcept;
  void start_heartbeat_clock(std::uint64_t now_ms) noexcept;
  protocol::RpdoCmd stop_command(protocol::CtrlWord control) noexcept;

  HwConfig config_;
  bool ramp_active_ = false;
  double ramp_left_ = 0.0;
  double ramp_right_ = 0.0;
  std::uint64_t last_ramp_ms_ = 0;
  HwState state_ = HwState::kInactive;
  FaultReason fault_reason_ = FaultReason::kNone;
  double left_pos_ = 0.0;
  double right_pos_ = 0.0;
  double left_vel_ = 0.0;
  double right_vel_ = 0.0;
  std::uint32_t tx_seq_ = 0;
  std::uint64_t last_valid_fb_ms_ = 0;
  std::uint64_t last_remote_heartbeat_ms_ = 0;
  std::uint32_t last_fb_seq_ = 0;
  std::uint32_t consecutive_crc_errors_ = 0;
  std::uint32_t consecutive_seq_stall_ = 0;
  std::uint32_t recovery_good_frames_ = 0;
  bool has_fb_seq_ = false;
  bool recovery_disable_sent_ = false;
  std::uint64_t last_heartbeat_ms_ = 0;
  std::uint64_t uptime_start_ms_ = 0;
  bool heartbeat_clock_started_ = false;
  protocol::Emcy last_emcy_{};
  protocol::Heartbeat remote_heartbeat_{};
};

}  // namespace robostack::hw_can

#endif  // ROBOSTACK_HW_CAN_CAN_HW_CORE_HPP_
