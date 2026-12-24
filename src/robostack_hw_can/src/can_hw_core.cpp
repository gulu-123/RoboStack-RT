#include "robostack_hw_can/can_hw_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "robostack_protocol/codec.hpp"

namespace robostack::hw_can {
namespace {

using protocol::CtrlWord;
using protocol::DecodeStatus;
using protocol::NodeState;

NodeState heartbeat_state(HwState state) noexcept {
  switch (state) {
    case HwState::kInactive:
    case HwState::kRecovering:
      return NodeState::kPreOperational;
    case HwState::kActive:
      return NodeState::kOperational;
    case HwState::kFault:
      return NodeState::kStopped;
  }
  return NodeState::kStopped;
}

bool expired(std::uint64_t now, std::uint64_t last, std::uint32_t limit) noexcept {
  return now >= last && now - last > limit;
}

std::uint32_t nonzero(std::uint32_t value, std::uint32_t fallback) noexcept {
  return value == 0 ? fallback : value;
}

float wheel_command(double command, double limit) noexcept {
  if (!std::isfinite(command)) {
    return 0.0F;
  }
  return static_cast<float>(std::clamp(command, -limit, limit));
}

}  // namespace

CanHwCore::CanHwCore(const HwConfig& config) noexcept : config_(config) {
  const HwConfig defaults{};
  if (!std::isfinite(config_.recovery_ramp_rate_rad_s2) ||
      config_.recovery_ramp_rate_rad_s2 < 0.0) {
    config_.recovery_ramp_rate_rad_s2 = 0.0;
  }
  config_.heartbeat_period_ms = nonzero(config_.heartbeat_period_ms, defaults.heartbeat_period_ms);
  config_.heartbeat_timeout_ms =
      nonzero(config_.heartbeat_timeout_ms, defaults.heartbeat_timeout_ms);
  config_.max_consecutive_crc_errors =
      nonzero(config_.max_consecutive_crc_errors, defaults.max_consecutive_crc_errors);
  config_.max_seq_stall_frames =
      nonzero(config_.max_seq_stall_frames, defaults.max_seq_stall_frames);
  config_.recovery_valid_frames =
      nonzero(config_.recovery_valid_frames, defaults.recovery_valid_frames);
  if (!std::isfinite(config_.max_vel_rad_s) || config_.max_vel_rad_s <= 0.0) {
    config_.max_vel_rad_s = defaults.max_vel_rad_s;
  }
  config_.max_vel_rad_s =
      std::min(config_.max_vel_rad_s, static_cast<double>(std::numeric_limits<float>::max()));
}

protocol::RpdoCmd CanHwCore::activate(std::uint64_t now_ms) noexcept {
  start_heartbeat_clock(now_ms);
  reset_feedback_tracking();
  enter_active(now_ms);
  last_heartbeat_ms_ = now_ms;
  return stop_command(CtrlWord::kDisable);
}

protocol::RpdoCmd CanHwCore::deactivate() noexcept {
  state_ = HwState::kInactive;
  reset_feedback_tracking();
  last_remote_heartbeat_ms_ = 0;
  return stop_command(CtrlWord::kDisable);
}

void CanHwCore::reset_feedback_tracking() noexcept {
  ramp_active_ = false;
  has_fb_seq_ = false;
  last_fb_seq_ = 0;
  consecutive_crc_errors_ = 0;
  consecutive_seq_stall_ = 0;
  recovery_good_frames_ = 0;
  recovery_disable_sent_ = false;
}

void CanHwCore::enter_active(std::uint64_t now_ms) noexcept {
  state_ = HwState::kActive;
  fault_reason_ = FaultReason::kNone;
  last_emcy_ = {};
  consecutive_crc_errors_ = 0;
  consecutive_seq_stall_ = 0;
  recovery_good_frames_ = 0;
  recovery_disable_sent_ = false;
  last_valid_fb_ms_ = now_ms;
  last_remote_heartbeat_ms_ = now_ms;
}

protocol::RpdoCmd CanHwCore::stop_command(CtrlWord control) noexcept {
  return {++tx_seq_, 0.0F, 0.0F, control};
}

void CanHwCore::latch_fault(FaultReason reason) noexcept {
  ramp_active_ = false;
  recovery_good_frames_ = 0;
  recovery_disable_sent_ = false;
  if (state_ != HwState::kFault) {
    state_ = HwState::kFault;
    fault_reason_ = reason;
    consecutive_crc_errors_ = 0;
    consecutive_seq_stall_ = 0;
  }
}

void CanHwCore::on_link_down(std::uint64_t) noexcept {
  recovery_good_frames_ = 0;
  if (state_ == HwState::kActive || state_ == HwState::kRecovering) {
    latch_fault(FaultReason::kLinkDown);
  }
}

void CanHwCore::on_recovery_disable_sent() noexcept {
  if (state_ == HwState::kRecovering) {
    recovery_disable_sent_ = true;
  }
}

void CanHwCore::start_heartbeat_clock(std::uint64_t now_ms) noexcept {
  if (!heartbeat_clock_started_) {
    uptime_start_ms_ = now_ms;
    last_heartbeat_ms_ = now_ms;
    heartbeat_clock_started_ = true;
  }
}

WheelFeedback CanHwCore::feedback() const noexcept {
  return {left_pos_, right_pos_, left_vel_, right_vel_};
}

void CanHwCore::on_feedback(const std::uint8_t* data, std::uint8_t len,
                            std::uint64_t now_ms) noexcept {
  protocol::TpdoFb message{};
  const auto result = protocol::decode_tpdo_fb(data, len, message);
  if (result != DecodeStatus::kOk) {
    recovery_good_frames_ = 0;
    if (result == DecodeStatus::kCrcMismatch &&
        (state_ == HwState::kActive || state_ == HwState::kRecovering) &&
        ++consecutive_crc_errors_ >= config_.max_consecutive_crc_errors) {
      latch_fault(FaultReason::kFeedbackCrc);
    }
    return;
  }

  consecutive_crc_errors_ = 0;
  left_pos_ = message.left_pos;
  right_pos_ = message.right_pos;
  left_vel_ = message.left_vel;
  right_vel_ = message.right_vel;
  const bool feedback_gap = expired(now_ms, last_valid_fb_ms_, config_.watchdog_timeout_ms);
  last_valid_fb_ms_ = now_ms;
  if (state_ == HwState::kInactive) {
    return;
  }

  const std::uint32_t delta = message.seq - last_fb_seq_;
  const bool repeated = has_fb_seq_ && delta == 0;
  // A forward delta below half the serial space also covers UINT32_MAX -> 0.
  const bool progressing = !has_fb_seq_ || (delta != 0 && delta < 0x80000000U);
  last_fb_seq_ = message.seq;
  has_fb_seq_ = true;

  if (state_ == HwState::kFault) {
    if (feedback_gap || !progressing) {
      recovery_good_frames_ = 0;
    }
    if (progressing && ++recovery_good_frames_ >= config_.recovery_valid_frames) {
      state_ = HwState::kRecovering;
      last_remote_heartbeat_ms_ = now_ms;
    }
    return;
  }

  if (state_ == HwState::kRecovering && feedback_gap) {
    latch_fault(FaultReason::kFeedbackTimeout);
    return;
  }
  consecutive_seq_stall_ = repeated ? consecutive_seq_stall_ + 1 : 0;
  if (consecutive_seq_stall_ >= config_.max_seq_stall_frames) {
    latch_fault(FaultReason::kFeedbackSeqStall);
  } else if (state_ == HwState::kActive && message.status_word == protocol::StatusWord::kFault) {
    latch_fault(FaultReason::kFeedbackStatus);
  } else if (state_ == HwState::kRecovering && recovery_disable_sent_ && progressing &&
             message.status_word != protocol::StatusWord::kFault) {
    enter_active(now_ms);
    if (config_.recovery_ramp_rate_rad_s2 > 0.0) {
      ramp_active_ = true;
      ramp_left_ = ramp_right_ = 0.0;
      last_ramp_ms_ = now_ms;
    }
  }
}

void CanHwCore::on_can_frame(std::uint16_t can_id, const std::uint8_t* data, std::uint8_t len,
                             std::uint64_t now_ms) noexcept {
  switch (can_id) {
    case protocol::kTpdoFbCanId:
      on_feedback(data, len, now_ms);
      break;
    case protocol::kEmcyCanId: {
      protocol::Emcy message{};
      if (protocol::decode_emcy(data, len, message) == DecodeStatus::kOk &&
          message.error_code != protocol::ErrorCode::kNone) {
        last_emcy_ = message;
        if (state_ != HwState::kInactive) {
          latch_fault(FaultReason::kEmcy);
        }
      }
      break;
    }
    case protocol::kHeartbeatCanId:
      if (protocol::decode_heartbeat(data, len, remote_heartbeat_) == DecodeStatus::kOk) {
        last_remote_heartbeat_ms_ = now_ms;
      }
      break;
    default:
      break;
  }
}

TxActions CanHwCore::prepare_tx(double left_vel_cmd, double right_vel_cmd,
                                std::uint64_t now_ms) noexcept {
  const bool monitoring = state_ == HwState::kActive || state_ == HwState::kRecovering;
  const bool feedback_timeout = expired(now_ms, last_valid_fb_ms_, config_.watchdog_timeout_ms);
  if (monitoring && feedback_timeout) {
    latch_fault(FaultReason::kFeedbackTimeout);
  } else if (monitoring &&
             expired(now_ms, last_remote_heartbeat_ms_, config_.heartbeat_timeout_ms)) {
    latch_fault(FaultReason::kHeartbeatTimeout);
  } else if (state_ == HwState::kFault && feedback_timeout) {
    recovery_good_frames_ = 0;
  }

  TxActions tx{};
  if (state_ == HwState::kActive) {
    const double limit = config_.max_vel_rad_s;
    tx.command = {++tx_seq_, wheel_command(left_vel_cmd, limit),
                  wheel_command(right_vel_cmd, limit), CtrlWord::kEnable};
    if (ramp_active_) {
      const auto elapsed = now_ms - std::min(now_ms, last_ramp_ms_);
      const double dt = std::min<std::uint64_t>(elapsed, 50) * 1e-3;
      const double delta = config_.recovery_ramp_rate_rad_s2 * dt;
      last_ramp_ms_ = now_ms;
      const double left = tx.command.left_vel_cmd;
      const double right = tx.command.right_vel_cmd;
      ramp_left_ = std::clamp(left, ramp_left_ - delta, ramp_left_ + delta);
      ramp_right_ = std::clamp(right, ramp_right_ - delta, ramp_right_ + delta);
      ramp_active_ = std::abs(left - ramp_left_) > 1e-4 || std::abs(right - ramp_right_) > 1e-4;
      tx.command.left_vel_cmd = static_cast<float>(ramp_left_);
      tx.command.right_vel_cmd = static_cast<float>(ramp_right_);
    }
  } else {
    tx.command = stop_command(state_ == HwState::kFault ? CtrlWord::kEStop : CtrlWord::kDisable);
  }

  start_heartbeat_clock(now_ms);
  const auto period = config_.heartbeat_period_ms;
  if (period != 0 && now_ms >= last_heartbeat_ms_ && now_ms - last_heartbeat_ms_ >= period) {
    const auto elapsed = now_ms - last_heartbeat_ms_;
    // Keep the periodic phase even if a cycle wakes up late.
    last_heartbeat_ms_ = now_ms - elapsed % period;
    tx.emit_heartbeat = true;
    tx.heartbeat = {heartbeat_state(state_), static_cast<std::uint32_t>(now_ms - uptime_start_ms_)};
  }
  return tx;
}

}  // namespace robostack::hw_can
