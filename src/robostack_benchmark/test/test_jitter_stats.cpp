#include <gtest/gtest.h>

#include "robostack_benchmark/jitter_stats.hpp"

namespace robostack::benchmark {
namespace {

TEST(JitterStats, EmptyInputHasZeroSummary) {
  const auto summary = compute_jitter_summary({}, 2000.0);
  EXPECT_EQ(summary.sample_count, 0U);
  EXPECT_EQ(summary.seq_gaps, 0U);
  EXPECT_EQ(summary.overrun_count, 0U);
  EXPECT_DOUBLE_EQ(summary.mean_dt_us, 0.0);
  EXPECT_DOUBLE_EQ(summary.p50_jitter_us, 0.0);
  EXPECT_DOUBLE_EQ(summary.p90_jitter_us, 0.0);
  EXPECT_DOUBLE_EQ(summary.p99_jitter_us, 0.0);
  EXPECT_DOUBLE_EQ(summary.p999_jitter_us, 0.0);
  EXPECT_DOUBLE_EQ(summary.max_jitter_us, 0.0);
}

TEST(JitterStats, NominalIntervalsHaveNoJitter) {
  const std::vector<JitterSample> normal(50, {1, 0, 0, 2000.0, 0.0});
  const auto summary = compute_jitter_summary(normal, 2000.0);
  EXPECT_EQ(summary.sample_count, 50U);
  EXPECT_EQ(summary.seq_gaps, 0U);
  EXPECT_EQ(summary.overrun_count, 0U);
  EXPECT_DOUBLE_EQ(summary.mean_dt_us, 2000.0);
  EXPECT_DOUBLE_EQ(summary.p999_jitter_us, 0.0);
  EXPECT_DOUBLE_EQ(summary.max_jitter_us, 0.0);
}

TEST(JitterStats, LongTailIsDistinguishedFromMedian) {
  std::vector<JitterSample> data(1000, {1, 0, 0, 2001.0, 1.0});
  for (std::size_t i = 0; i < 15; ++i) {
    data[i] = {1, 0, 0, 2300.0, 300.0};
  }
  data[0] = {1, 0, 0, 8000.0, 6000.0};
  data[1] = {1, 0, 0, 4000.0, 2000.0};
  const auto summary = compute_jitter_summary(data, 2000.0);
  EXPECT_DOUBLE_EQ(summary.p50_jitter_us, 1.0);
  EXPECT_DOUBLE_EQ(summary.p90_jitter_us, 1.0);
  EXPECT_DOUBLE_EQ(summary.p99_jitter_us, 300.0);
  EXPECT_DOUBLE_EQ(summary.p999_jitter_us, 2000.0);
  EXPECT_DOUBLE_EQ(summary.max_jitter_us, 6000.0);
  EXPECT_EQ(summary.overrun_count, 2U);
}

TEST(JitterStats, SequenceGapsAndStrictOverrunBoundary) {
  const std::vector<JitterSample> data{
      {4, 2, 0, 2500.0, 500.0},
      {8, 3, 0, 2500.25, 500.25},
      {9, 0, 0, 2000.0, 0.0},
  };
  const auto summary = compute_jitter_summary(data, 2000.0);
  EXPECT_EQ(summary.seq_gaps, 5U);
  EXPECT_EQ(summary.overrun_count, 1U);
  EXPECT_DOUBLE_EQ(summary.mean_dt_us, 7000.25 / 3);
  EXPECT_EQ(compute_jitter_summary(data, 2000.0, 499.0).overrun_count, 2U);
}

}  // namespace
}  // namespace robostack::benchmark
