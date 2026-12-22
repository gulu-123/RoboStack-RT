#pragma once
#include <pthread.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <memory>

#include "robostack_hw_can/spsc_ring_buffer.hpp"

namespace robostack::hw_can {
struct TxTraceRecord {
  std::uint32_t seq;
  std::uint64_t t_before_ns;
  std::uint64_t t_after_ns;
  std::uint8_t send_ok;
};
static_assert(std::is_trivially_copyable_v<TxTraceRecord>);

class TxTraceLogger {
 public:
  /// Start an explicitly SCHED_OTHER writer, or return null on failure.
  static std::unique_ptr<TxTraceLogger> open(const char* path) noexcept;
  /// Stop after the producer is quiescent. Join, drain and close.
  ~TxTraceLogger() noexcept;
  /// Single producer only. Full queues discard the new record.
  void record(const TxTraceRecord& item) noexcept { queue_.try_push(item); }

 private:
  TxTraceLogger() = default;
  static void* run(void* context) noexcept;
  void drain() noexcept;
  SpscRingBuffer<TxTraceRecord, 8192> queue_;
  std::atomic<bool> stop_{false};
  pthread_t worker_{};
  std::FILE* file_ = nullptr;
  std::uint64_t written_ = 0;
  bool started_ = false;
  bool failed_ = false;
};
}  // namespace robostack::hw_can
