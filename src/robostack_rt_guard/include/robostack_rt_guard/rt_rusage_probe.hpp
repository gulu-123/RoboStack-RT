#pragma once
#include <sys/resource.h>
#include <unistd.h>

#include <cstdio>

namespace robostack {
/** @brief Two snapshots from one Linux thread. File output is lifecycle-only. */
class RtRusageProbe {
 public:
  /** @brief Take the warmup boundary snapshot. */
  void start() noexcept {
    tid_ = gettid();
    started_ = getrusage(RUSAGE_THREAD, &begin_) == 0;
    finished_ = false;
  }
  /** @brief Refuse to subtract counters from different threads. */
  void finish() noexcept {
    if (started_ && !finished_ && tid_ == gettid())
      finished_ = getrusage(RUSAGE_THREAD, &end_) == 0;
  }
  /** @brief Persist only complete measurements after leaving the loop. */
  bool save(const char* path) const noexcept {
    if (!finished_)
      return false;
    auto* f = std::fopen(path, "w");
    if (!f)
      return false;
    const int n =
        std::fprintf(f,
                     "{\"tid\":%d,\"delta_minflt\":%ld,\"delta_majflt\":%ld,"
                     "\"delta_nvcsw\":%ld,\"delta_nivcsw\":%ld}\n",
                     tid_, end_.ru_minflt - begin_.ru_minflt, end_.ru_majflt - begin_.ru_majflt,
                     end_.ru_nvcsw - begin_.ru_nvcsw, end_.ru_nivcsw - begin_.ru_nivcsw);
    return std::fclose(f) == 0 && n > 0;
  }

 private:
  rusage begin_{}, end_{};
  pid_t tid_ = 0;
  bool started_ = false, finished_ = false;
};
}  // namespace robostack
