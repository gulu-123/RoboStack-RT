#include <gtest/gtest.h>
#include <unistd.h>

#include "robostack_blackbox/can_sniffer.hpp"
#include "robostack_blackbox/disk_guard.hpp"
#include "robostack_blackbox/proc_monitor.hpp"
namespace robostack::blackbox {
TEST(History, FullRateRosWindow) {
  TimeWindowBuffer<int> buffer(10 * kSecond, kRosCapacity);
  for (int i = 0; i <= 7500; ++i) {
    const auto stamp = i * 2000000LL;
    if (i == 5000)
      buffer.freeze(stamp);
    buffer.push(stamp, 1);
    if (i % 25 == 0)
      buffer.push(stamp, 2);
  }
  auto rows = buffer.take(15 * kSecond);
  ASSERT_EQ(rows.size(), 7802u);
  EXPECT_EQ(rows.front().first, 0);
  EXPECT_EQ(rows.back().first, 15 * kSecond);
  EXPECT_EQ(buffer.drops(), 0u);
}
TEST(History, TimeAndCount) {
  TimeWindowBuffer<int> b(10, 3);
  for (int t : {0, 1, 2, 3, 12})
    b.push(t, t);
  auto rows = b.take(12);
  ASSERT_EQ(rows.size(), 3u);
  EXPECT_EQ(rows.front().first, 2);
  EXPECT_EQ(b.drops(), 1u);
}
TEST(History, FreezeIncludesBothEdges) {
  TimeWindowBuffer<int> b(10, 100);
  for (int i = 0; i <= 20; ++i)
    b.push(i, i);
  b.freeze(20);
  for (int i = 21; i <= 26; ++i)
    b.push(i, i);
  auto rows = b.take(25);
  ASSERT_EQ(rows.size(), 16u);
  EXPECT_EQ(rows.front().first, 10);
  EXPECT_EQ(rows.back().first, 25);
}
TEST(Trigger, Debounce) {
  Gate g(5, 20);
  EXPECT_TRUE(g.trigger(1));
  EXPECT_FALSE(g.trigger(3));
  EXPECT_FALSE(g.begin_dump(5));
  EXPECT_TRUE(g.begin_dump(6));
  EXPECT_FALSE(g.trigger(7));
  EXPECT_FALSE(g.begin_dump(8));
  g.finish(10);
  EXPECT_FALSE(g.rearm(29));
  EXPECT_FALSE(g.trigger(29));
  EXPECT_TRUE(g.rearm(30));
  EXPECT_TRUE(g.trigger(30));
}
TEST(Disk, Watermark) {
  EXPECT_FALSE(enough((1ULL << 30) - 1));
  EXPECT_TRUE(enough(1ULL << 30));
  EXPECT_TRUE(enough(available("."), 0));
  EXPECT_THROW(available("/proc/self/no_such_dir"), std::system_error);
}
TEST(Can, ValidEmergencyOnly) {
  canfd_frame f{};
  f.can_id = 0x81;
  f.len = 3;
  EXPECT_FALSE(is_fault(f));
  f.data[0] = 1;
  f.data[1] = 16;
  EXPECT_TRUE(is_fault(f));
  f.len = 2;
  EXPECT_FALSE(is_fault(f));
  f.len = 3;
  f.can_id |= CAN_EFF_FLAG;
  EXPECT_FALSE(is_fault(f));
}
TEST(Metrics, Self) {
  ProcMonitor p(getpid());
  auto m = p.sample();
  EXPECT_GT(m.available, 0);
  EXPECT_GT(m.rss, 0);
}
}  // namespace robostack::blackbox
