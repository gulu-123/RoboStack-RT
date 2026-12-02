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
      return NodeState::kPreOperational;
    case HwState::kActive:
      return NodeState::kOperational;
    case HwState::kFault:
      return NodeState::kStopped;
  }
  return NodeState::kStopped;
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
  if (config_.heartbeat_period_ms == 0) {
    config_.heartbeat_period_ms = defaults.heartbeat_period_ms;
  }
  if (!std::isfinite(config_.max_vel_rad_s) || config_.max_vel_rad_s <= 0.0) {
    config_.max_vel_rad_s = defaults.max_vel_rad_s;
  }
  config_.max_vel_rad_s =
      std::min(config_.max_vel_rad_s, static_cast<double>(std::numeric_limits<float>::max()));
}

protocol::RpdoCmd CanHwCore::activate(std::uint64_t now_ms) noexcept {
  start_heartbeat_clock(now_ms);
  state_ = HwState::kActive;
  fault_reason_ = FaultReason::kNone;
  last_emcy_ = {};
  last_valid_fb_ms_ = now_ms;
  last_heartbeat_ms_ = now_ms;
  return stop_command(CtrlWord::kDisable);
}

protocol::RpdoCmd CanHwCore::deactivate() noexcept {
  state_ = HwState::kInactive;
  return stop_command(CtrlWord::kDisable);
}

protocol::RpdoCmd CanHwCore::stop_command(CtrlWord control) noexcept {
  return {++tx_seq_, 0.0F, 0.0F, control};
}

void CanHwCore::latch_fault(FaultReason reason) noexcept {
  if (state_ != HwState::kFault) {
    state_ = HwState::kFault;
    fault_reason_ = reason;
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

void CanHwCore::on_can_frame(std::uint16_t can_id, const std::uint8_t* data, std::uint8_t len,
                             std::uint64_t now_ms) noexcept {
  switch (can_id) {
    case protocol::kTpdoFbCanId: {
      protocol::TpdoFb message{};
      const auto result = protocol::decode_tpdo_fb(data, len, message);
      if (result == DecodeStatus::kOk) {
        left_pos_ = message.left_pos;
        right_pos_ = message.right_pos;
        left_vel_ = message.left_vel;
        right_vel_ = message.right_vel;
        last_valid_fb_ms_ = now_ms;
        if (state_ == HwState::kActive && message.status_word == protocol::StatusWord::kFault) {
          latch_fault(FaultReason::kFeedbackStatus);
        }
      } else if (state_ == HwState::kActive && result == DecodeStatus::kCrcMismatch) {
        latch_fault(FaultReason::kFeedbackCrc);
      }
      break;
    }
    case protocol::kEmcyCanId: {
      protocol::Emcy message{};
      if (protocol::decode_emcy(data, len, message) == DecodeStatus::kOk &&
          message.error_code != protocol::ErrorCode::kNone) {
        last_emcy_ = message;
        latch_fault(FaultReason::kEmcy);
      }
      break;
    }
    case protocol::kHeartbeatCanId:
      protocol::decode_heartbeat(data, len, remote_heartbeat_);
      break;
    default:
      break;
  }
}

TxActions CanHwCore::prepare_tx(double left_vel_cmd, double right_vel_cmd,
                                std::uint64_t now_ms) noexcept {
  if (state_ == HwState::kActive && now_ms >= last_valid_fb_ms_ &&
      now_ms - last_valid_fb_ms_ > config_.watchdog_timeout_ms) {
    latch_fault(FaultReason::kFeedbackTimeout);
  }

  TxActions tx{};
  if (state_ == HwState::kActive) {
    const double limit = config_.max_vel_rad_s;
    tx.command = {++tx_seq_, wheel_command(left_vel_cmd, limit),
                  wheel_command(right_vel_cmd, limit), CtrlWord::kEnable};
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
