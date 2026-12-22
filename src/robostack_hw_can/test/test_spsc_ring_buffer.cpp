#include <gtest/gtest.h>
#include <unistd.h>

#include <fstream>
#include <string>
#include <thread>

#include "robostack_hw_can/spsc_ring_buffer.hpp"
#include "robostack_hw_can/tx_trace_logger.hpp"

namespace robostack::hw_can {
namespace {
TEST(Spsc, EmptyAndFifo) {
  SpscRingBuffer<int, 4> q;
  int out = -1;
  EXPECT_FALSE(q.try_pop(out));
  EXPECT_TRUE(q.try_push(7));
  EXPECT_TRUE(q.try_push(8));
  EXPECT_EQ(q.size_approx(), 2U);
  EXPECT_TRUE(q.try_pop(out));
  EXPECT_EQ(out, 7);
  EXPECT_TRUE(q.try_pop(out));
  EXPECT_EQ(out, 8);
  EXPECT_FALSE(q.try_pop(out));
}
TEST(Spsc, FullDropsNewestAndReset) {
  SpscRingBuffer<int, 2> q;
  EXPECT_TRUE(q.try_push(1));
  EXPECT_TRUE(q.try_push(2));
  for (int i = 0; i < 17; ++i)
    EXPECT_FALSE(q.try_push(3));
  EXPECT_EQ(q.dropped_count(), 17U);
  int value = 0;
  ASSERT_TRUE(q.try_pop(value));
  EXPECT_EQ(value, 1);
  q.reset();
  EXPECT_EQ(q.dropped_count(), 0U);
  EXPECT_FALSE(q.try_pop(value));
}
TEST(Spsc, ReusesEverySlot) {
  SpscRingBuffer<int, 8> q;
  for (int i = 0; i < 128; ++i) {
    ASSERT_TRUE(q.try_push(i));
    int out = 0;
    ASSERT_TRUE(q.try_pop(out));
    ASSERT_EQ(i, out);
  }
}
TEST(Spsc, ConcurrentSequenceAndIntegrity) {
  struct Item {
    unsigned seq;
    unsigned inverse;
  };
  constexpr unsigned kCount = 200000;
  SpscRingBuffer<Item, 64> q;
  std::atomic<bool> done{false};
  std::uint64_t retries = 0;
  std::thread producer([&] {
    for (unsigned i = 0; i < kCount; ++i) {
      while (!q.try_push({i, ~i})) {
        ++retries;
        std::this_thread::yield();
      }
    }
    done.store(true, std::memory_order_release);
  });
  unsigned received = 0;
  bool intact = true;
  Item out{};
  while (true) {
    const bool finished = done.load(std::memory_order_acquire);
    if (q.try_pop(out)) {
      if (out.seq != received || out.inverse != ~received)
        intact = false;
      ++received;
    } else if (finished)
      break;
    else
      std::this_thread::yield();
  }
  producer.join();
  EXPECT_TRUE(intact);
  EXPECT_EQ(received, kCount);
  EXPECT_EQ(q.dropped_count(), retries);
  EXPECT_EQ(q.size_approx(), 0U);
}
TEST(TxTrace, DisabledAndUnwritable) {
  EXPECT_FALSE(TxTraceLogger::open(nullptr));
  EXPECT_FALSE(TxTraceLogger::open(""));
  EXPECT_FALSE(TxTraceLogger::open("/dev/null/invalid"));
}
TEST(TxTrace, DrainOnDestruction) {
  char name[] = "/tmp/robotrace-XXXXXX";
  const int fd = mkstemp(name);
  ASSERT_GE(fd, 0);
  close(fd);
  {
    auto log = TxTraceLogger::open(name);
    ASSERT_TRUE(log);
    for (unsigned i = 0; i < 8192; i++)
      log->record({i, 100, 1334, 0});
  }
  std::ifstream input(name);
  unlink(name);
  std::string line;
  ASSERT_TRUE(std::getline(input, line));
  EXPECT_EQ(line, "seq,t_before_ns,t_after_ns,call_us,send_ok");
  for (unsigned i = 0; i < 8192; i++) {
    ASSERT_TRUE(std::getline(input, line));
    ASSERT_EQ(line, std::to_string(i) + ",100,1334,1.234,0");
  }
  EXPECT_FALSE(std::getline(input, line));
}
}  // namespace
}  // namespace robostack::hw_can
