#include "robostack_motor_sim/motor_sim_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "robostack_protocol/codec.hpp"

namespace robostack::motor_sim {
namespace {

using protocol::CtrlWord;
using protocol::DecodeStatus;
using protocol::ErrorCode;
using protocol::NodeState;
using protocol::StatusWord;

constexpr double kMaxFloat = std::numeric_limits<float>::max();

bool positive_finite(double value) noexcept {
  return std::isfinite(value) && value > 0.0;
}

SimConfig normalized(SimConfig config) noexcept {
  const SimConfig defaults{};
  if (!positive_finite(config.dt_sec)) {
    config.dt_sec = defaults.dt_sec;
  }
  if (!positive_finite(config.tau_sec)) {
    config.tau_sec = defaults.tau_sec;
  }
  if (!positive_finite(config.max_vel_rad_s)) {
    config.max_vel_rad_s = defaults.max_vel_rad_s;
  }
  config.max_vel_rad_s = std::min(config.max_vel_rad_s, kMaxFloat);
  if (config.heartbeat_period_ms == 0) {
    config.heartbeat_period_ms = defaults.heartbeat_period_ms;
  }
  return config;
}

NodeState heartbeat_state(StatusWord state) noexcept {
  switch (state) {
    case StatusWord::kReady:
      return NodeState::kPreOperational;
    case StatusWord::kRunning:
      return NodeState::kOperational;
    case StatusWord::kFault:
      return NodeState::kStopped;
  }
  return NodeState::kStopped;
}

float feedback_value(double value) noexcept {
  return static_cast<float>(std::clamp(value, -kMaxFloat, kMaxFloat));
}

}  // namespace

MotorSimCore::MotorSimCore(const SimConfig& config, std::uint64_t start_ms) noexcept
    : config_(normalized(config)),
      alpha_(std::clamp(config_.dt_sec / config_.tau_sec, 0.0, 1.0)),
      start_ms_(start_ms),
      last_heartbeat_ms_(start_ms) {}

void MotorSimCore::stop(StatusWord state) noexcept {
  state_ = state;
  left_target_ = 0.0;
  right_target_ = 0.0;
}

void MotorSimCore::on_rpdo_frame(const std::uint8_t* data, std::uint8_t len,
                                 std::uint64_t now_ms) noexcept {
  protocol::RpdoCmd command{};
  const auto decoded = protocol::decode_rpdo_cmd(data, len, command);
  if (decoded == DecodeStatus::kCrcMismatch) {
    stop(StatusWord::kFault);
    if (!crc_latched_) {
      crc_latched_ = true;
      crc_pending_ = true;
    }
    return;
  }
  if (decoded != DecodeStatus::kOk) {
    return;
  }

  switch (command.ctrl_word) {
    case CtrlWord::kEStop:
      stop(StatusWord::kFault);
      break;
    case CtrlWord::kDisable:
      stop(StatusWord::kReady);
      crc_latched_ = false;
      break;
    case CtrlWord::kEnable:
      if (state_ != StatusWord::kFault) {
        const double limit = config_.max_vel_rad_s;
        left_target_ = std::clamp(static_cast<double>(command.left_vel_cmd), -limit, limit);
        right_target_ = std::clamp(static_cast<double>(command.right_vel_cmd), -limit, limit);
        state_ = StatusWord::kRunning;
        last_valid_cmd_ms_ = now_ms;
      }
      break;
  }
}

StepOutput MotorSimCore::step(std::uint64_t now_ms) noexcept {
  if (state_ == StatusWord::kRunning && now_ms >= last_valid_cmd_ms_ &&
      now_ms - last_valid_cmd_ms_ > config_.watchdog_timeout_ms) {
    stop(StatusWord::kFault);
    watchdog_pending_ = true;
  }

  left_vel_ += alpha_ * (left_target_ - left_vel_);
  right_vel_ += alpha_ * (right_target_ - right_vel_);
  left_pos_ += left_vel_ * config_.dt_sec;
  right_pos_ += right_vel_ * config_.dt_sec;

  StepOutput output{};
  output.feedback = {++seq_,
                     feedback_value(left_pos_),
                     feedback_value(right_pos_),
                     feedback_value(left_vel_),
                     feedback_value(right_vel_),
                     state_};
  if (now_ms >= last_heartbeat_ms_ && now_ms - last_heartbeat_ms_ >= config_.heartbeat_period_ms) {
    const auto elapsed = now_ms - last_heartbeat_ms_;
    // Keep the original phase while skipping missed heartbeats.
    last_heartbeat_ms_ = now_ms - elapsed % config_.heartbeat_period_ms;
    output.emit_heartbeat = true;
    output.heartbeat = {heartbeat_state(state_), static_cast<std::uint32_t>(now_ms - start_ms_)};
  }
  if (watchdog_pending_) {
    output.emit_emcy = true;
    output.emcy = {ErrorCode::kWatchdogTimeout, 0x01};
    watchdog_pending_ = false;
  } else if (crc_pending_) {
    output.emit_emcy = true;
    output.emcy = {ErrorCode::kCrcError, 0x02};
    crc_pending_ = false;
  }
  return output;
}

}  // namespace robostack::motor_sim
