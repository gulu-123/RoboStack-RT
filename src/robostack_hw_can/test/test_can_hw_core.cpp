#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <limits>

#include "robostack_hw_can/can_hw_core.hpp"
#include "robostack_protocol/codec.hpp"
#include "robostack_protocol/crc32.hpp"

namespace robostack::hw_can {
namespace {

using protocol::CtrlWord;
using protocol::ErrorCode;
using protocol::NodeState;
using protocol::StatusWord;
using Payload = std::array<std::uint8_t, protocol::kMaxFrameLength>;

constexpr protocol::TpdoFb kFeedback{99, 1.25F, -2.5F, 3.5F, -4.5F, StatusWord::kRunning};

void feedback(CanHwCore& core, const protocol::TpdoFb& message, std::uint64_t now_ms) {
  Payload payload{};
  const auto len = protocol::encode_tpdo_fb(message, payload);
  ASSERT_EQ(len, protocol::kTpdoFbFrameLength);
  core.on_can_frame(protocol::kTpdoFbCanId, payload.data(), len, now_ms);
}

void emergency(CanHwCore& core, ErrorCode code, std::uint8_t reg, std::uint64_t now_ms) {
  Payload payload{};
  const auto len = protocol::encode_emcy({code, reg}, payload);
  ASSERT_EQ(len, protocol::kEmcyFrameLength);
  core.on_can_frame(protocol::kEmcyCanId, payload.data(), len, now_ms);
}

void expect_stopped(const protocol::RpdoCmd& command, CtrlWord control) {
  EXPECT_EQ(command.ctrl_word, control);
  EXPECT_FLOAT_EQ(command.left_vel_cmd, 0.0F);
  EXPECT_FLOAT_EQ(command.right_vel_cmd, 0.0F);
}

TEST(CanHwCore, ActivateReturnsDisableThenEnablesWithClampedTargets) {
  CanHwCore core;
  EXPECT_EQ(core.state(), HwState::kInactive);
  const auto startup = core.activate(100);
  EXPECT_EQ(startup.seq, 1U);
  expect_stopped(startup, CtrlWord::kDisable);

  const auto first = core.prepare_tx(22.0, -40.0, 100);
  EXPECT_EQ(first.command.seq, 2U);
  EXPECT_EQ(first.command.ctrl_word, CtrlWord::kEnable);
  EXPECT_FLOAT_EQ(first.command.left_vel_cmd, 20.0F);
  EXPECT_FLOAT_EQ(first.command.right_vel_cmd, -20.0F);
  EXPECT_FALSE(first.emit_heartbeat);

  const auto next = core.prepare_tx(-30.0, 2.5, 102);
  EXPECT_EQ(next.command.seq, 3U);
  EXPECT_FLOAT_EQ(next.command.left_vel_cmd, -20.0F);
  EXPECT_FLOAT_EQ(next.command.right_vel_cmd, 2.5F);
}

TEST(CanHwCore, ValidFeedbackUpdatesBothWheelsAndRefreshesWatchdog) {
  CanHwCore core;
  core.activate(100);
  feedback(core, kFeedback, 140);
  const auto wheels = core.feedback();
  EXPECT_DOUBLE_EQ(wheels.left_pos, 1.25);
  EXPECT_DOUBLE_EQ(wheels.right_pos, -2.5);
  EXPECT_DOUBLE_EQ(wheels.left_vel, 3.5);
  EXPECT_DOUBLE_EQ(wheels.right_vel, -4.5);

  EXPECT_EQ(core.prepare_tx(1.0, 2.0, 190).command.ctrl_word, CtrlWord::kEnable);
  expect_stopped(core.prepare_tx(1.0, 2.0, 191).command, CtrlWord::kEStop);
  EXPECT_EQ(core.fault_reason(), FaultReason::kFeedbackTimeout);
}

TEST(CanHwCore, WatchdogAllowsFirstFiftyMillisecondsThenLatches) {
  CanHwCore core;
  core.activate(100);
  EXPECT_EQ(core.prepare_tx(9.0, -8.0, 150).command.ctrl_word, CtrlWord::kEnable);
  const auto timeout = core.prepare_tx(9.0, -8.0, 151);
  EXPECT_EQ(core.state(), HwState::kFault);
  EXPECT_EQ(core.fault_reason(), FaultReason::kFeedbackTimeout);
  expect_stopped(timeout.command, CtrlWord::kEStop);
  feedback(core, kFeedback, 152);
  expect_stopped(core.prepare_tx(9.0, -8.0, 152).command, CtrlWord::kEStop);
}

TEST(CanHwCore, EmcyLatchesFaultAndRecordsTheEmergency) {
  CanHwCore core;
  core.activate(0);
  emergency(core, ErrorCode::kNone, 0x11, 2);
  EXPECT_EQ(core.state(), HwState::kActive);
  EXPECT_EQ(core.last_emcy().error_reg, 0);
  emergency(core, ErrorCode::kBusOff, 0x07, 3);
  EXPECT_EQ(core.state(), HwState::kFault);
  EXPECT_EQ(core.fault_reason(), FaultReason::kEmcy);
  EXPECT_EQ(core.last_emcy().error_code, ErrorCode::kBusOff);
  EXPECT_EQ(core.last_emcy().error_reg, 0x07);
  feedback(core, kFeedback, 4);
  expect_stopped(core.prepare_tx(5.0, -8.0, 4).command, CtrlWord::kEStop);
}

TEST(CanHwCore, FaultStatusFeedbackUpdatesValuesAndLatchesFault) {
  CanHwCore core;
  core.activate(0);
  auto message = kFeedback;
  message.status_word = StatusWord::kFault;
  feedback(core, message, 2);
  EXPECT_EQ(core.state(), HwState::kFault);
  EXPECT_EQ(core.fault_reason(), FaultReason::kFeedbackStatus);
  EXPECT_DOUBLE_EQ(core.feedback().left_pos, message.left_pos);
  feedback(core, kFeedback, 3);
  expect_stopped(core.prepare_tx(3.0, -2.0, 3).command, CtrlWord::kEStop);
}

TEST(CanHwCore, CrcGlitchesAreClearedByValidFeedback) {
  CanHwCore core;
  core.activate(0);
  feedback(core, kFeedback, 2);
  Payload wire{};
  const auto len =
      protocol::encode_tpdo_fb({100, 70.0F, 80.0F, 2.0F, 3.0F, StatusWord::kRunning}, wire);
  ASSERT_EQ(len, protocol::kTpdoFbFrameLength);
  wire[4] ^= 1;
  for (std::uint64_t now : {3, 4}) {
    core.on_can_frame(protocol::kTpdoFbCanId, wire.data(), len, now);
    EXPECT_EQ(core.state(), HwState::kActive);
    EXPECT_DOUBLE_EQ(core.feedback().left_pos, kFeedback.left_pos);
  }
  feedback(core, kFeedback, 5);
  for (std::uint64_t now : {6, 7}) {
    core.on_can_frame(protocol::kTpdoFbCanId, wire.data(), len, now);
    EXPECT_EQ(core.state(), HwState::kActive);
  }
  core.on_can_frame(protocol::kTpdoFbCanId, wire.data(), len, 8);
  EXPECT_EQ(core.state(), HwState::kFault);
  EXPECT_EQ(core.fault_reason(), FaultReason::kFeedbackCrc);
  EXPECT_DOUBLE_EQ(core.feedback().left_pos, kFeedback.left_pos);
  EXPECT_DOUBLE_EQ(core.feedback().right_pos, kFeedback.right_pos);
  expect_stopped(core.prepare_tx(7.0, -9.0, 8).command, CtrlWord::kEStop);
}

TEST(CanHwCore, NonFiniteCommandsZeroOnlyTheAffectedWheel) {
  CanHwCore core;
  core.activate(100);
  constexpr double kInf = std::numeric_limits<double>::infinity();
  for (double invalid : {std::numeric_limits<double>::quiet_NaN(), kInf, -kInf}) {
    const auto left = core.prepare_tx(invalid, -7.0, 100);
    EXPECT_EQ(left.command.ctrl_word, CtrlWord::kEnable);
    EXPECT_FLOAT_EQ(left.command.left_vel_cmd, 0.0F);
    EXPECT_FLOAT_EQ(left.command.right_vel_cmd, -7.0F);
    const auto right = core.prepare_tx(7.0, invalid, 100);
    EXPECT_EQ(right.command.ctrl_word, CtrlWord::kEnable);
    EXPECT_FLOAT_EQ(right.command.left_vel_cmd, 7.0F);
    EXPECT_FLOAT_EQ(right.command.right_vel_cmd, 0.0F);
  }
  EXPECT_EQ(core.state(), HwState::kActive);
  EXPECT_EQ(core.fault_reason(), FaultReason::kNone);
}

TEST(CanHwCore, DisableAndReactivateClearsFaultAndRestartsGracePeriod) {
  CanHwCore core;
  EXPECT_EQ(core.activate(0).seq, 1U);
  emergency(core, ErrorCode::kCrcError, 0x02, 10);
  const auto fault = core.prepare_tx(9.0, -9.0, 11);
  EXPECT_EQ(fault.command.seq, 2U);
  expect_stopped(fault.command, CtrlWord::kEStop);

  const auto shutdown = core.deactivate();
  EXPECT_EQ(shutdown.seq, 3U);
  expect_stopped(shutdown, CtrlWord::kDisable);
  expect_stopped(core.prepare_tx(7.0, -7.0, 90).command, CtrlWord::kDisable);
  const auto restart = core.activate(100);
  EXPECT_EQ(restart.seq, 5U);
  expect_stopped(restart, CtrlWord::kDisable);
  EXPECT_EQ(core.fault_reason(), FaultReason::kNone);
  EXPECT_EQ(core.last_emcy().error_code, ErrorCode::kNone);

  const auto active = core.prepare_tx(2.0, -3.0, 150);
  EXPECT_EQ(active.command.seq, 6U);
  EXPECT_EQ(active.command.ctrl_word, CtrlWord::kEnable);
  EXPECT_FLOAT_EQ(active.command.left_vel_cmd, 2.0F);
  EXPECT_FLOAT_EQ(active.command.right_vel_cmd, -3.0F);
}

TEST(CanHwCore, InvalidFeedbackDoesNotRefreshWatchdog) {
  CanHwCore core;
  core.activate(0);
  Payload bytes{};
  const auto len = protocol::encode_tpdo_fb(kFeedback, bytes);
  ASSERT_EQ(len, protocol::kTpdoFbFrameLength);
  std::array<std::uint8_t, 27> truncated{};
  std::copy_n(bytes.begin(), truncated.size(), truncated.begin());
  core.on_can_frame(protocol::kTpdoFbCanId, truncated.data(), truncated.size(), 35);

  bytes[20] = 0xFF;
  const auto crc = protocol::compute_crc32(bytes.data(), 24);
  for (unsigned i = 0; i < 4; ++i) {
    bytes[24 + i] = static_cast<std::uint8_t>(crc >> (8U * i));
  }
  core.on_can_frame(protocol::kTpdoFbCanId, bytes.data(), len, 49);
  EXPECT_DOUBLE_EQ(core.feedback().left_pos, 0.0);
  EXPECT_EQ(core.prepare_tx(1.0, 1.0, 50).command.ctrl_word, CtrlWord::kEnable);
  expect_stopped(core.prepare_tx(1.0, 1.0, 51).command, CtrlWord::kEStop);
  EXPECT_EQ(core.fault_reason(), FaultReason::kFeedbackTimeout);
}

TEST(CanHwCore, HeartbeatUsesAlignedDeadlinesAndReportsState) {
  CanHwCore core;
  EXPECT_FALSE(core.prepare_tx(0.0, 0.0, 100).emit_heartbeat);
  const auto inactive = core.prepare_tx(0.0, 0.0, 157);
  ASSERT_TRUE(inactive.emit_heartbeat);
  EXPECT_EQ(inactive.heartbeat.node_state, NodeState::kPreOperational);
  EXPECT_EQ(inactive.heartbeat.uptime_ms, 57U);
  EXPECT_FALSE(core.prepare_tx(0.0, 0.0, 199).emit_heartbeat);
  EXPECT_TRUE(core.prepare_tx(0.0, 0.0, 200).emit_heartbeat);

  core.activate(210);
  feedback(core, kFeedback, 254);
  const auto operational = core.prepare_tx(0.0, 0.0, 260);
  ASSERT_TRUE(operational.emit_heartbeat);
  EXPECT_EQ(operational.heartbeat.node_state, NodeState::kOperational);
  emergency(core, ErrorCode::kWatchdogTimeout, 0x01, 263);
  const auto fault = core.prepare_tx(0.0, 0.0, 310);
  ASSERT_TRUE(fault.emit_heartbeat);
  EXPECT_EQ(fault.heartbeat.node_state, NodeState::kStopped);

  Payload bytes{};
  const auto len = protocol::encode_heartbeat({NodeState::kOperational, 12345}, bytes);
  ASSERT_EQ(len, protocol::kHeartbeatFrameLength);
  core.on_can_frame(protocol::kHeartbeatCanId, bytes.data(), len, 311);
  bytes[0] = 0xFF;
  core.on_can_frame(protocol::kHeartbeatCanId, bytes.data(), len, 312);
  EXPECT_EQ(core.remote_heartbeat().node_state, NodeState::kOperational);
  EXPECT_EQ(core.remote_heartbeat().uptime_ms, 12345U);
}

void feedback_seq(CanHwCore& core, std::uint32_t seq, std::uint64_t now_ms,
                  StatusWord status = StatusWord::kFault) {
  auto message = kFeedback;
  message.seq = seq;
  message.status_word = status;
  feedback(core, message, now_ms);
}

void heartbeat(CanHwCore& core, std::uint64_t now_ms) {
  Payload bytes{};
  const auto len = protocol::encode_heartbeat({NodeState::kOperational, 123}, bytes);
  ASSERT_EQ(len, protocol::kHeartbeatFrameLength);
  core.on_can_frame(protocol::kHeartbeatCanId, bytes.data(), len, now_ms);
}

TEST(CanHwCore, FifthRepeatedSequenceLatchesAndAnAdvanceClearsTheStreak) {
  CanHwCore core;
  core.activate(0);
  feedback_seq(core, 100, 0, StatusWord::kRunning);
  for (std::uint64_t now = 1; now <= 4; ++now) {
    feedback_seq(core, 100, now, StatusWord::kRunning);
    ASSERT_EQ(core.state(), HwState::kActive);
  }
  feedback_seq(core, 101, 5, StatusWord::kRunning);
  for (std::uint64_t now = 6; now <= 9; ++now) {
    feedback_seq(core, 101, now, StatusWord::kRunning);
    ASSERT_EQ(core.state(), HwState::kActive);
  }
  feedback_seq(core, 101, 10, StatusWord::kRunning);
  EXPECT_EQ(core.fault_reason(), FaultReason::kFeedbackSeqStall);
  expect_stopped(core.prepare_tx(1.0, 1.0, 10).command, CtrlWord::kEStop);
}

TEST(CanHwCore, RemoteHeartbeatHasIndependentGraceAndDeadline) {
  for (const bool send_heartbeats : {false, true}) {
    CanHwCore core;
    core.activate(0);
    for (std::uint32_t now = 2; now <= 200; now += 2) {
      if (send_heartbeats && now % 50 == 0) {
        heartbeat(core, now);
      }
      feedback_seq(core, now / 2, now, StatusWord::kRunning);
      EXPECT_EQ(core.prepare_tx(1.0, 1.0, now).command.ctrl_word, CtrlWord::kEnable);
    }
    feedback_seq(core, 101, 201, StatusWord::kRunning);
    const auto tx = core.prepare_tx(1.0, 1.0, 201);
    if (send_heartbeats) {
      EXPECT_EQ(tx.command.ctrl_word, CtrlWord::kEnable);
      EXPECT_EQ(core.remote_heartbeat().uptime_ms, 123U);
    } else {
      EXPECT_EQ(core.fault_reason(), FaultReason::kHeartbeatTimeout);
      expect_stopped(tx.command, CtrlWord::kEStop);
    }
  }
}

TEST(CanHwCore, RecoveryRequiresTenGoodFramesAndSuccessfulDisableBeforeReady) {
  CanHwCore core;
  core.activate(100);
  emergency(core, ErrorCode::kCrcError, 2, 101);
  for (std::uint32_t seq = 1; seq <= 9; ++seq) {
    feedback_seq(core, seq, 101 + seq);
    ASSERT_EQ(core.state(), HwState::kFault);
    expect_stopped(core.prepare_tx(6.0, -4.0, 101 + seq).command, CtrlWord::kEStop);
  }
  feedback_seq(core, 10, 111);
  ASSERT_EQ(core.state(), HwState::kRecovering);
  const auto disable = core.prepare_tx(6.0, -4.0, 150);
  expect_stopped(disable.command, CtrlWord::kDisable);
  ASSERT_TRUE(disable.emit_heartbeat);
  EXPECT_EQ(disable.heartbeat.node_state, NodeState::kPreOperational);

  // The first Disable can be rejected by the socket or still be under preparation.
  feedback_seq(core, 11, 151, StatusWord::kReady);
  EXPECT_EQ(core.state(), HwState::kRecovering);
  expect_stopped(core.prepare_tx(6.0, -4.0, 151).command, CtrlWord::kDisable);
  core.on_recovery_disable_sent();
  feedback_seq(core, 11, 152, StatusWord::kReady);
  EXPECT_EQ(core.state(), HwState::kRecovering);
  feedback_seq(core, 12, 153);
  EXPECT_EQ(core.state(), HwState::kRecovering);
  feedback_seq(core, 13, 154, StatusWord::kReady);
  EXPECT_EQ(core.state(), HwState::kActive);
  EXPECT_EQ(core.fault_reason(), FaultReason::kNone);
  EXPECT_EQ(core.last_emcy().error_code, ErrorCode::kNone);
  const auto enabled = core.prepare_tx(6.0, -4.0, 154);
  EXPECT_EQ(enabled.command.ctrl_word, CtrlWord::kEnable);
  EXPECT_FLOAT_EQ(enabled.command.left_vel_cmd, 6.0F);
  EXPECT_FLOAT_EQ(enabled.command.right_vel_cmd, -4.0F);
}

TEST(CanHwCore, LinkDownResetsPartialRecoveryAndDisarmsHandshake) {
  CanHwCore core;
  core.activate(0);
  core.on_link_down(1);
  EXPECT_EQ(core.fault_reason(), FaultReason::kLinkDown);
  for (std::uint32_t seq = 1; seq <= 5; ++seq) {
    feedback_seq(core, seq, seq + 1);
  }
  core.on_link_down(7);
  for (std::uint32_t seq = 6; seq <= 14; ++seq) {
    feedback_seq(core, seq, seq + 2);
    ASSERT_EQ(core.state(), HwState::kFault);
  }
  feedback_seq(core, 15, 17);
  ASSERT_EQ(core.state(), HwState::kRecovering);
  core.on_recovery_disable_sent();
  core.on_link_down(18);
  EXPECT_EQ(core.fault_reason(), FaultReason::kLinkDown);
  feedback_seq(core, 16, 19, StatusWord::kReady);
  expect_stopped(core.prepare_tx(1.0, 1.0, 19).command, CtrlWord::kEStop);
}

TEST(CanHwCore, RecoveryFeedbackTimeoutCannotBeClearedByALateReadyFrame) {
  HwConfig config{};
  config.recovery_valid_frames = 1;
  for (const bool late_feedback : {false, true}) {
    CanHwCore core(config);
    core.activate(100);
    core.on_link_down(101);
    feedback_seq(core, 1, 102);
    ASSERT_EQ(core.state(), HwState::kRecovering);
    expect_stopped(core.prepare_tx(1.0, 1.0, 152).command, CtrlWord::kDisable);
    core.on_recovery_disable_sent();
    if (late_feedback) {
      feedback_seq(core, 2, 153, StatusWord::kReady);
    }
    expect_stopped(core.prepare_tx(1.0, 1.0, 153).command, CtrlWord::kEStop);
    EXPECT_EQ(core.fault_reason(), FaultReason::kFeedbackTimeout);
  }
}

TEST(CanHwCore, FaultStreakRequiresConsecutiveFreshForwardFeedbackAcrossWrap) {
  HwConfig config{};
  config.recovery_valid_frames = 3;
  CanHwCore core(config);
  core.activate(0);
  core.on_link_down(1);
  feedback_seq(core, 10, 2);
  feedback_seq(core, 11, 3);
  expect_stopped(core.prepare_tx(0.0, 0.0, 54).command, CtrlWord::kEStop);
  feedback_seq(core, 12, 55);
  feedback_seq(core, 11, 56);
  EXPECT_EQ(core.state(), HwState::kFault);
  feedback_seq(core, 0xFFFFFFFEU, 57);
  feedback_seq(core, 0xFFFFFFFFU, 58);
  feedback_seq(core, 0, 59);
  EXPECT_EQ(core.state(), HwState::kFault);
  feedback_seq(core, 1, 60);
  EXPECT_EQ(core.state(), HwState::kRecovering);
}

TEST(CanHwCore, InactiveDriverCannotRecoverIntoAnEnabledDriver) {
  CanHwCore core;
  emergency(core, ErrorCode::kBusOff, 4, 0);
  core.on_link_down(1);
  for (std::uint32_t seq = 1; seq <= 12; ++seq) {
    feedback_seq(core, seq, seq + 1, StatusWord::kReady);
  }
  core.on_recovery_disable_sent();
  EXPECT_EQ(core.state(), HwState::kInactive);
  expect_stopped(core.prepare_tx(4.0, 4.0, 20).command, CtrlWord::kDisable);
}

TEST(CanHwCore, RecoveryFallsBackOnCrcStallAndEmergency) {
  HwConfig config{};
  config.recovery_valid_frames = 1;
  for (const auto reason :
       {FaultReason::kFeedbackCrc, FaultReason::kFeedbackSeqStall, FaultReason::kEmcy}) {
    SCOPED_TRACE(static_cast<int>(reason));
    CanHwCore core(config);
    core.activate(0);
    core.on_link_down(1);
    feedback_seq(core, 1, 2);
    ASSERT_EQ(core.state(), HwState::kRecovering);
    core.on_recovery_disable_sent();
    if (reason == FaultReason::kFeedbackCrc) {
      Payload wire{};
      const auto len = protocol::encode_tpdo_fb(kFeedback, wire);
      ASSERT_EQ(len, protocol::kTpdoFbFrameLength);
      wire[4] ^= 1;
      for (std::uint64_t now = 3; now < 5; ++now) {
        core.on_can_frame(protocol::kTpdoFbCanId, wire.data(), len, now);
        ASSERT_EQ(core.state(), HwState::kRecovering);
      }
      core.on_can_frame(protocol::kTpdoFbCanId, wire.data(), len, 5);
    } else if (reason == FaultReason::kFeedbackSeqStall) {
      for (std::uint64_t now = 3; now < 7; ++now) {
        feedback_seq(core, 1, now, StatusWord::kReady);
        ASSERT_EQ(core.state(), HwState::kRecovering);
      }
      feedback_seq(core, 1, 7, StatusWord::kReady);
    } else {
      emergency(core, ErrorCode::kWatchdogTimeout, 1, 3);
    }
    EXPECT_EQ(core.fault_reason(), reason);
    expect_stopped(core.prepare_tx(2.0, 3.0, 8).command, CtrlWord::kEStop);
  }
}

TEST(CanHwCore, FaultRecoveryStreakIsClearedByBadCrcAndRepeatedSequence) {
  HwConfig config{};
  config.recovery_valid_frames = 3;
  CanHwCore core(config);
  core.activate(0);
  core.on_link_down(1);
  feedback_seq(core, 1, 2);
  feedback_seq(core, 2, 3);
  Payload wire{};
  const auto len = protocol::encode_tpdo_fb(kFeedback, wire);
  ASSERT_EQ(len, protocol::kTpdoFbFrameLength);
  wire[4] ^= 1;
  core.on_can_frame(protocol::kTpdoFbCanId, wire.data(), len, 4);
  feedback_seq(core, 3, 5);
  feedback_seq(core, 4, 6);
  ASSERT_EQ(core.state(), HwState::kFault);
  feedback_seq(core, 4, 7);
  feedback_seq(core, 5, 8);
  feedback_seq(core, 6, 9);
  ASSERT_EQ(core.state(), HwState::kFault);
  feedback_seq(core, 7, 10);
  EXPECT_EQ(core.state(), HwState::kRecovering);
}

void recover(CanHwCore& core, std::uint32_t start) {
  core.on_link_down(start);
  for (unsigned i = 1; i <= 10; ++i) {
    feedback_seq(core, start + i, start + i);
  }
  expect_stopped(core.prepare_tx(3.6, -1.0, start + 10).command, CtrlWord::kDisable);
  core.on_recovery_disable_sent();
  feedback_seq(core, start + 11, start + 11, StatusWord::kReady);
  ASSERT_EQ(core.state(), HwState::kActive);
}

TEST(CanHwCore, RampOnlyOnRecoveryUntilBothTargetsReached) {
  HwConfig config;
  config.recovery_ramp_rate_rad_s2 = 20.0;
  CanHwCore core(config);
  core.activate(0);
  EXPECT_FLOAT_EQ(core.prepare_tx(3.6, -1.0, 0).command.left_vel_cmd, 3.6F);
  recover(core, 1);
  for (unsigned i = 0; i <= 90; ++i) {
    const auto now = 12 + 2 * i;
    feedback_seq(core, 13 + i, now, StatusWord::kRunning);
    const auto cmd = core.prepare_tx(3.6, -1.0, now).command;
    EXPECT_EQ(cmd.ctrl_word, CtrlWord::kEnable);
    EXPECT_NEAR(cmd.left_vel_cmd, std::min(3.6, 0.04 * i), 1e-5);
    EXPECT_NEAR(cmd.right_vel_cmd, -std::min(1.0, 0.04 * i), 1e-5);
  }
  EXPECT_FLOAT_EQ(core.prepare_tx(-3.0, 0.0, 194).command.left_vel_cmd, -3.0F);
}

TEST(CanHwCore, RampCapsLongGapAndRestartsAfterSecondFault) {
  HwConfig config;
  config.recovery_ramp_rate_rad_s2 = 20.0;
  CanHwCore core(config);
  core.activate(0);
  recover(core, 0);
  feedback_seq(core, 12, 51, StatusWord::kRunning);
  EXPECT_FLOAT_EQ(core.prepare_tx(3.6, -1.0, 81).command.left_vel_cmd, 1.0F);
  core.on_link_down(82);
  expect_stopped(core.prepare_tx(3.6, -1.0, 82).command, CtrlWord::kEStop);
  recover(core, 83);
  EXPECT_FLOAT_EQ(core.prepare_tx(3.6, -1.0, 96).command.left_vel_cmd, 0.04F);
  core.deactivate();
  core.activate(97);
  EXPECT_FLOAT_EQ(core.prepare_tx(3.6, -1.0, 98).command.left_vel_cmd, 3.6F);
}

TEST(CanHwCore, DefaultAndInvalidRatesLeaveRecoveryUnrestricted) {
  for (const double rate :
       {HwConfig{}.recovery_ramp_rate_rad_s2, -1.0, std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN()}) {
    HwConfig config;
    config.recovery_ramp_rate_rad_s2 = rate;
    CanHwCore core(config);
    core.activate(0);
    recover(core, 0);
    EXPECT_FLOAT_EQ(core.prepare_tx(3.6, -1.0, 11).command.left_vel_cmd, 3.6F);
  }
}

}  // namespace
}  // namespace robostack::hw_can
