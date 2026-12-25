#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include "robostack_hw_can/can_fd_socket.hpp"
#include "robostack_hw_can/can_hw_core.hpp"
#include "robostack_hw_can/tx_trace_logger.hpp"
#include "robostack_protocol/codec.hpp"
#include "robostack_rt_guard/rt_guard_scope.hpp"

namespace robostack::hw_can {
class GuardTransportTest : public testing::Test {
 protected:
  CanFdSocket driver_, peer_;
  void SetUp() override {
    // CI has no CAP_NET_ADMIN. Keep real nonblocking frame reads and writes.
    int pair[2];
    ASSERT_EQ(socketpair(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0, pair), 0);
    driver_.fd_ = pair[0];
    peer_.fd_ = pair[1];
  }
};

TEST_F(GuardTransportTest, CleanAcrossFaultAndRecovery) {
  ASSERT_NE(robostack_rt_guard_summary, nullptr);
  auto logger = TxTraceLogger::open("/dev/null");
  ASSERT_TRUE(logger);
  HwConfig config;
  config.recovery_ramp_rate_rad_s2 = 20.0;
  CanHwCore core(config);
  core.activate(0);
  bool fault = false, disabled = false, recovered = false;
  robostack_rt_guard_reset();
  for (uint32_t i = 1; i <= 10000; ++i) {
    std::array<uint8_t, protocol::kMaxFrameLength> payload{};
    protocol::TpdoFb fb{};
    fb.seq = i;
    const auto len = protocol::encode_tpdo_fb(fb, payload);
    ASSERT_EQ(peer_.write_frame(protocol::kTpdoFbCanId, payload, len), IoStatus::kOk);
    canfd_frame frame{};
    IoStatus status;
    {
      RtGuardScope guard;
      status = driver_.read_frame(frame);
      if (i == 5000)
        core.on_link_down(2 * i);
      else if (status == IoStatus::kOk)
        core.on_can_frame(frame.can_id, frame.data, frame.len, 2 * i);
    }
    ASSERT_EQ(status, IoStatus::kOk);
    {
      RtGuardScope guard;
      const auto cmd = core.prepare_tx(3.6, -3.6, 2 * i).command;
      const auto size = protocol::encode_rpdo_cmd(cmd, payload);
      status = driver_.write_frame(protocol::kRpdoCmdCanId, payload, size);
      logger->record({cmd.seq, 0, 0, static_cast<uint8_t>(status == IoStatus::kOk)});
      if (cmd.ctrl_word == protocol::CtrlWord::kEStop)
        fault = true;
      if (cmd.ctrl_word == protocol::CtrlWord::kDisable && status == IoStatus::kOk) {
        core.on_recovery_disable_sent();
        disabled = fault;
      }
      if (disabled && cmd.left_vel_cmd > 3.5F)
        recovered = true;
    }
    ASSERT_EQ(status, IoStatus::kOk);
    ASSERT_EQ(peer_.read_frame(frame), IoStatus::kOk);
  }
  const auto s = robostack_rt_guard_summary();
  EXPECT_TRUE(recovered);
  EXPECT_GE(s.guarded_entries, 20000U);
  EXPECT_EQ(s.total_violations, 0U);
}
}  // namespace robostack::hw_can
