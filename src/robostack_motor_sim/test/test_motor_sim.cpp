#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include "robostack_motor_sim/can_fd_socket.hpp"
#include "robostack_motor_sim/motor_sim_core.hpp"
#include "robostack_protocol/codec.hpp"
#include "robostack_protocol/crc32.hpp"

namespace robostack::motor_sim {
namespace {

using protocol::CtrlWord;
using protocol::ErrorCode;
using protocol::NodeState;
using protocol::StatusWord;
using Payload = std::array<std::uint8_t, protocol::kMaxFrameLength>;

Payload command_frame(CtrlWord control, float left, float right) {
  Payload wire{};
  EXPECT_EQ(protocol::encode_rpdo_cmd({1, left, right, control}, wire),
            protocol::kRpdoCmdFrameLength);
  return wire;
}

void command(MotorSimCore& sim, std::uint64_t now_ms, CtrlWord control, float left = 0,
             float right = 0) {
  const auto wire = command_frame(control, left, right);
  sim.on_rpdo_frame(wire.data(), protocol::kRpdoCmdFrameLength, now_ms);
}

TEST(MotorSimCore, InitialStateIsIdleAndPreOperational) {
  MotorSimCore sim({}, 1000);
  for (std::uint64_t elapsed = 0; elapsed <= 200; elapsed += 2) {
    const auto output = sim.step(1000 + elapsed);
    EXPECT_EQ(output.feedback.seq, elapsed / 2 + 1);
    EXPECT_EQ(output.feedback.status_word, StatusWord::kReady);
    EXPECT_FLOAT_EQ(output.feedback.left_pos, 0.0F);
    EXPECT_FLOAT_EQ(output.feedback.right_pos, 0.0F);
    EXPECT_FLOAT_EQ(output.feedback.left_vel, 0.0F);
    EXPECT_FLOAT_EQ(output.feedback.right_vel, 0.0F);
    EXPECT_FALSE(output.emit_emcy);
    const bool heartbeat = elapsed > 0 && elapsed % 50 == 0;
    ASSERT_EQ(output.emit_heartbeat, heartbeat);
    if (heartbeat) {
      EXPECT_EQ(output.heartbeat.node_state, NodeState::kPreOperational);
      EXPECT_EQ(output.heartbeat.uptime_ms, elapsed);
    }
  }
}

TEST(MotorSimCore, FollowsDiscreteFirstOrderResponseAndClampedTargets) {
  MotorSimCore sim;
  double expected_pos = 0.0;
  float previous_pos = 0.0F;
  for (unsigned tick = 1; tick <= 200; ++tick) {
    const std::uint64_t now = (tick - 1) * 2;
    command(sim, now, CtrlWord::kEnable, 100.0F, -100.0F);
    const auto output = sim.step(now);
    const double expected_vel = 20.0 * (1.0 - std::pow(0.96, tick));
    expected_pos += expected_vel * 0.002;
    EXPECT_EQ(output.feedback.seq, tick);
    EXPECT_EQ(output.feedback.status_word, StatusWord::kRunning);
    EXPECT_NEAR(output.feedback.left_vel, expected_vel, 2e-6);
    EXPECT_NEAR(output.feedback.right_vel, -expected_vel, 2e-6);
    EXPECT_NEAR(output.feedback.left_pos, expected_pos, 2e-6);
    EXPECT_NEAR(output.feedback.right_pos, -expected_pos, 2e-6);
    EXPECT_GT(output.feedback.left_pos, previous_pos);
    EXPECT_LE(output.feedback.left_vel, 20.0F);
    EXPECT_FALSE(output.emit_emcy);
    if (output.emit_heartbeat) {
      EXPECT_EQ(output.heartbeat.node_state, NodeState::kOperational);
    }
    previous_pos = output.feedback.left_pos;
  }
}

TEST(MotorSimCore, WatchdogUsesStrictTimeoutAndDeceleratesOnceFaulted) {
  MotorSimCore sim;
  command(sim, 0, CtrlWord::kEnable, 10.0F, -10.0F);
  sim.step(0);
  const auto deadline = sim.step(50);
  EXPECT_EQ(deadline.feedback.status_word, StatusWord::kRunning);
  EXPECT_FALSE(deadline.emit_emcy);

  const auto fault = sim.step(51);
  EXPECT_EQ(fault.feedback.status_word, StatusWord::kFault);
  ASSERT_TRUE(fault.emit_emcy);
  EXPECT_EQ(fault.emcy.error_code, ErrorCode::kWatchdogTimeout);
  EXPECT_EQ(fault.emcy.error_reg, 0x01);
  EXPECT_NEAR(fault.feedback.left_vel, 0.96 * deadline.feedback.left_vel, 1e-6);
  EXPECT_NEAR(fault.feedback.right_vel, 0.96 * deadline.feedback.right_vel, 1e-6);

  float previous = fault.feedback.left_vel;
  for (std::uint64_t now = 53; now <= 1101; now += 2) {
    const auto output = sim.step(now);
    EXPECT_EQ(output.feedback.status_word, StatusWord::kFault);
    EXPECT_FALSE(output.emit_emcy);
    EXPECT_LT(output.feedback.left_vel, previous);
    if (output.emit_heartbeat) {
      EXPECT_EQ(output.heartbeat.node_state, NodeState::kStopped);
    }
    previous = output.feedback.left_vel;
  }
  EXPECT_NEAR(previous, 0.0F, 1e-8);
}

TEST(MotorSimCore, CrcFaultLatchesAndEmitsOnceUntilDisable) {
  MotorSimCore sim;
  command(sim, 0, CtrlWord::kEnable, 10.0F);
  const auto moving = sim.step(0);
  auto corrupt = command_frame(CtrlWord::kEnable, 10.0F, 0.0F);
  corrupt[4] ^= 0x01;

  sim.on_rpdo_frame(corrupt.data(), protocol::kRpdoCmdFrameLength, 2);
  const auto fault = sim.step(2);
  EXPECT_EQ(fault.feedback.status_word, StatusWord::kFault);
  ASSERT_TRUE(fault.emit_emcy);
  EXPECT_EQ(fault.emcy.error_code, ErrorCode::kCrcError);
  EXPECT_EQ(fault.emcy.error_reg, 0x02);
  EXPECT_NEAR(fault.feedback.left_vel, 0.96 * moving.feedback.left_vel, 1e-6);

  sim.on_rpdo_frame(corrupt.data(), protocol::kRpdoCmdFrameLength, 4);
  EXPECT_FALSE(sim.step(4).emit_emcy);
  command(sim, 6, CtrlWord::kDisable);
  EXPECT_EQ(sim.step(6).feedback.status_word, StatusWord::kReady);
  sim.on_rpdo_frame(corrupt.data(), protocol::kRpdoCmdFrameLength, 8);
  const auto next_fault = sim.step(8);
  ASSERT_TRUE(next_fault.emit_emcy);
  EXPECT_EQ(next_fault.emcy.error_code, ErrorCode::kCrcError);
}

TEST(MotorSimCore, EStopRequiresDisableBeforeAnotherEnable) {
  MotorSimCore sim;
  command(sim, 0, CtrlWord::kEnable, 5.0F);
  const auto moving = sim.step(0);
  command(sim, 2, CtrlWord::kEStop);
  const auto stopped = sim.step(2);
  EXPECT_EQ(stopped.feedback.status_word, StatusWord::kFault);
  EXPECT_FALSE(stopped.emit_emcy);

  command(sim, 4, CtrlWord::kEnable, 20.0F);
  const auto locked = sim.step(4);
  EXPECT_EQ(locked.feedback.status_word, StatusWord::kFault);
  EXPECT_NEAR(locked.feedback.left_vel, moving.feedback.left_vel * 0.96 * 0.96, 1e-6);
  EXPECT_FALSE(locked.emit_emcy);

  command(sim, 6, CtrlWord::kDisable);
  EXPECT_EQ(sim.step(6).feedback.status_word, StatusWord::kReady);
  command(sim, 8, CtrlWord::kEnable, 20.0F);
  const auto resumed = sim.step(8);
  EXPECT_EQ(resumed.feedback.status_word, StatusWord::kRunning);
  EXPECT_GT(resumed.feedback.left_vel, locked.feedback.left_vel);
  EXPECT_FALSE(resumed.emit_emcy);
}

TEST(MotorSimCore, InvalidLengthAndCrcValidNanDoNotRefreshWatchdog) {
  MotorSimCore sim;
  command(sim, 0, CtrlWord::kEnable, 10.0F, -3.0F);
  const auto first = sim.step(0);
  const auto other = command_frame(CtrlWord::kEnable, -20.0F, 5.0F);
  std::array<std::uint8_t, 19> truncated{};
  std::copy_n(other.begin(), truncated.size(), truncated.begin());
  sim.on_rpdo_frame(truncated.data(), truncated.size(), 35);
  const auto second = sim.step(35);

  auto nan = other;
  nan[4] = 0;
  nan[5] = 0;
  nan[6] = 0xC0;
  nan[7] = 0x7F;
  const auto crc = protocol::compute_crc32(nan.data(), 16);
  for (unsigned i = 0; i < 4; ++i) {
    nan[16 + i] = static_cast<std::uint8_t>(crc >> (8 * i));
  }
  sim.on_rpdo_frame(nan.data(), protocol::kRpdoCmdFrameLength, 49);
  const auto third = sim.step(50);
  EXPECT_EQ(third.feedback.status_word, StatusWord::kRunning);
  EXPECT_FALSE(third.emit_emcy);
  EXPECT_NEAR(first.feedback.left_vel, 0.4, 1e-6);
  EXPECT_NEAR(second.feedback.left_vel, 10.0 * (1.0 - 0.96 * 0.96), 1e-6);
  EXPECT_NEAR(third.feedback.left_vel, 10.0 * (1.0 - 0.96 * 0.96 * 0.96), 1e-6);
  EXPECT_NEAR(third.feedback.right_vel, -3.0 * (1.0 - 0.96 * 0.96 * 0.96), 1e-6);

  const auto timeout = sim.step(51);
  EXPECT_EQ(timeout.feedback.status_word, StatusWord::kFault);
  ASSERT_TRUE(timeout.emit_emcy);
  EXPECT_EQ(timeout.emcy.error_code, ErrorCode::kWatchdogTimeout);
}

TEST(MotorSimCore, CapsAlphaAndSkipsMissedHeartbeatsWithoutChangingPhase) {
  SimConfig config{};
  config.tau_sec = 0.001;
  MotorSimCore sim(config, 100);
  command(sim, 100, CtrlWord::kEnable, -4.0F, 2.0F);
  const auto first = sim.step(100);
  EXPECT_FLOAT_EQ(first.feedback.left_vel, -4.0F);
  EXPECT_FLOAT_EQ(first.feedback.right_pos, 0.004F);
  command(sim, 100, CtrlWord::kDisable);

  const auto late = sim.step(276);
  ASSERT_TRUE(late.emit_heartbeat);
  EXPECT_EQ(late.heartbeat.uptime_ms, 176U);
  EXPECT_EQ(late.heartbeat.node_state, NodeState::kPreOperational);
  EXPECT_FALSE(sim.step(277).emit_heartbeat);
  EXPECT_FALSE(sim.step(299).emit_heartbeat);
  EXPECT_TRUE(sim.step(300).emit_heartbeat);
}

TEST(CanFdSocket, ClosedAndMovedFromSocketsReportErrors) {
  CanFdSocket socket;
  EXPECT_FALSE(socket.open(""));
  CanFdSocket moved(std::move(socket));
  CanFdSocket assigned;
  assigned = std::move(moved);
  canfd_frame frame{};
  Payload bytes{};
  // Move leaves the source in a defined, closed state.
  // NOLINTBEGIN(clang-analyzer-cplusplus.Move)
  EXPECT_EQ(socket.read_frame(frame), IoStatus::kError);
  EXPECT_EQ(moved.read_frame(frame), IoStatus::kError);
  // NOLINTEND(clang-analyzer-cplusplus.Move)
  EXPECT_EQ(assigned.write_frame(protocol::kTpdoFbCanId, bytes, 32), IoStatus::kError);
}

}  // namespace
}  // namespace robostack::motor_sim
