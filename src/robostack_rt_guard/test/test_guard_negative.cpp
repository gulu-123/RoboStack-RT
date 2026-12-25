#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cstdlib>
#include <vector>

#include "robostack_rt_guard/rt_guard_scope.hpp"

TEST(RtGuard, DetectsHeapInNestedScopes) {
  ASSERT_NE(robostack_rt_guard_summary, nullptr);
  robostack_rt_guard_reset();
  {
    robostack::RtGuardScope outer;
    {
      robostack::RtGuardScope inner;
      void* p = std::malloc(64);
      asm volatile("" : "+r"(p) : : "memory");
      std::free(p);
    }
    std::vector<int> v;
    v.push_back(1);
    asm volatile("" : : "r"(v.data()) : "memory");
  }
  const auto summary = robostack_rt_guard_summary();
  EXPECT_EQ(summary.guarded_entries, 2U);
  EXPECT_GE(summary.malloc_violations, 2U);
  EXPECT_GE(summary.free_violations, 2U);
}

TEST(RtGuard, DetectsMappingsAndFileOpens) {
  ASSERT_NE(robostack_rt_guard_summary, nullptr);
  robostack_rt_guard_reset();
  int a, b;
  {
    robostack::RtGuardScope guard;
    void* page = mmap(nullptr, 4096, PROT_READ, MAP_ANONYMOUS | MAP_PRIVATE, -1, 0);
    if (page != MAP_FAILED)
      munmap(page, 4096);
    a = open("/dev/null", O_RDONLY);
    b = openat(AT_FDCWD, "/dev/null", O_RDONLY);
  }
  if (a >= 0)
    close(a);
  if (b >= 0)
    close(b);
  const auto s = robostack_rt_guard_summary();
  EXPECT_EQ(s.mmap_violations, 2U);
  EXPECT_EQ(s.io_violations, 2U);
  EXPECT_EQ(s.total_violations, 4U);
}
