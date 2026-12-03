#ifndef ROBOSTACK_BENCHMARK_JITTER_STATS_HPP_
#define ROBOSTACK_BENCHMARK_JITTER_STATS_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace robostack::benchmark {

/** @brief One received frame and its period relative to the previous frame. */
struct JitterSample {
  std::uint32_t seq;
  std::uint32_t seq_gap;
  std::uint64_t timestamp_ns;
  double dt_us;
  double jitter_us;
};

/** @brief Aggregate receive-period and absolute-jitter measurements. */
struct JitterSummary {
  std::size_t sample_count = 0;
  std::uint64_t seq_gaps = 0;
  std::size_t overrun_count = 0;
  double mean_dt_us = 0;
  double p50_jitter_us = 0;
  double p90_jitter_us = 0;
  double p99_jitter_us = 0;
  double p999_jitter_us = 0;
  double max_jitter_us = 0;
};

/**
 * @brief Summarize samples using nearest-rank percentiles.
 * @param samples Collected intervals.
 * @param target_period_us Nominal target period in microseconds.
 * @param overrun_threshold_us Allowed excess over the target period.
 * @return Summary, or all zeroes when the range is empty.
 */
JitterSummary compute_jitter_summary(const std::vector<JitterSample>& samples,
                                     double target_period_us, double overrun_threshold_us = 500.0);

}  // namespace robostack::benchmark

#endif  // ROBOSTACK_BENCHMARK_JITTER_STATS_HPP_
