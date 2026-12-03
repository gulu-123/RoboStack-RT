#include <gtest/gtest.h>
#include <pthread.h>
#include <sched.h>

#include <cerrno>

#include "robostack_motor_sim/rt_config.hpp"

namespace robostack::motor_sim {
namespace {

TEST(RtConfig, ExplicitPrioritiesMustBeInFifoRange) {
  int priority = 0;
  EXPECT_TRUE(parse_rt_priority("1", priority));
  EXPECT_EQ(priority, 1);
  EXPECT_TRUE(parse_rt_priority("99", priority));
  EXPECT_EQ(priority, 99);
  for (const char* invalid : {"0", "-1", "100", "80.0", "80x", "", "999999999999"}) {
    EXPECT_FALSE(parse_rt_priority(invalid, priority));
    EXPECT_EQ(priority, 99);
  }
}

TEST(RtConfig, ExplicitCpuMustBeOnlineAndFitTheAffinityMask) {
  int cpu = -1;
  EXPECT_TRUE(parse_cpu_core("0", 6, cpu));
  EXPECT_EQ(cpu, 0);
  EXPECT_TRUE(parse_cpu_core("5", 6, cpu));
  EXPECT_EQ(cpu, 5);
  for (const char* invalid : {"-1", "-2", "6", "1.0", "", "2x", "999999999999"}) {
    EXPECT_FALSE(parse_cpu_core(invalid, 6, cpu));
    EXPECT_EQ(cpu, 5);
  }
  EXPECT_FALSE(parse_cpu_core("0", -1, cpu));
}

TEST(RtConfig, InvalidOptionsFailBeforeApplyingRealtimeSettings) {
  RtConfig config{};
  config.priority = 100;
  config.lock_memory = true;
  auto result = apply_rt_config(config);
  EXPECT_EQ(result.error, EINVAL);
  EXPECT_STREQ(result.operation, "--rt-prio");

  config.priority = 0;
  config.cpu_core = -2;
  result = apply_rt_config(config);
  EXPECT_EQ(result.error, EINVAL);
  EXPECT_STREQ(result.operation, "--cpu-core");
}

TEST(RtConfig, DefaultLeavesSchedulerAndAffinityUntouched) {
  int policy = -1;
  sched_param settings{};
  cpu_set_t affinity{};
  ASSERT_EQ(pthread_getschedparam(pthread_self(), &policy, &settings), 0);
  ASSERT_EQ(pthread_getaffinity_np(pthread_self(), sizeof(affinity), &affinity), 0);

  const auto result = apply_rt_config({});
  EXPECT_EQ(result.error, 0);
  EXPECT_EQ(result.operation, nullptr);

  int after_policy = -1;
  sched_param after_settings{};
  cpu_set_t after_affinity{};
  ASSERT_EQ(pthread_getschedparam(pthread_self(), &after_policy, &after_settings), 0);
  ASSERT_EQ(pthread_getaffinity_np(pthread_self(), sizeof(after_affinity), &after_affinity), 0);
  EXPECT_EQ(after_policy, policy);
  EXPECT_EQ(after_settings.sched_priority, settings.sched_priority);
  EXPECT_TRUE(CPU_EQUAL(&affinity, &after_affinity));
}

}  // namespace
}  // namespace robostack::motor_sim
