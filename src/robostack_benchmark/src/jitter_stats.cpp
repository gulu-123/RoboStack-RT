#include "robostack_benchmark/jitter_stats.hpp"

#include <algorithm>

namespace robostack::benchmark {
namespace {

double percentile(const std::vector<double>& sorted, std::size_t permille) noexcept {
  const auto count = sorted.size();
  // Split the product to keep nearest-rank arithmetic within size_t.
  const auto rank = (count / 1000) * permille + ((count % 1000) * permille + 999) / 1000;
  return sorted[rank - 1];
}

}  // namespace

JitterSummary compute_jitter_summary(const std::vector<JitterSample>& samples,
                                     double target_period_us, double overrun_threshold_us) {
  JitterSummary result{};
  result.sample_count = samples.size();
  if (samples.empty()) {
    return result;
  }

  std::vector<double> sorted;
  sorted.reserve(samples.size());
  double total_dt = 0;
  for (const auto& sample : samples) {
    result.seq_gaps += sample.seq_gap;
    if (sample.dt_us > target_period_us + overrun_threshold_us) {
      ++result.overrun_count;
    }
    total_dt += sample.dt_us;
    sorted.push_back(sample.jitter_us);
  }
  std::sort(sorted.begin(), sorted.end());
  result.mean_dt_us = total_dt / static_cast<double>(samples.size());
  result.p50_jitter_us = percentile(sorted, 500);
  result.p90_jitter_us = percentile(sorted, 900);
  result.p99_jitter_us = percentile(sorted, 990);
  result.p999_jitter_us = percentile(sorted, 999);
  result.max_jitter_us = sorted.back();
  return result;
}

}  // namespace robostack::benchmark
