#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace robostack::hw_can {
/// Single producer and single consumer. Counters wrap by unsigned arithmetic.
template <class T, std::size_t Capacity>
class SpscRingBuffer {
  static_assert(Capacity >= 2 && (Capacity & (Capacity - 1)) == 0, "Capacity must be power of two");
  static_assert(std::is_trivially_copyable_v<T>, "T must be trivially copyable");
  static_assert(std::is_nothrow_copy_assignable_v<T>);
  static_assert(std::atomic<std::size_t>::is_always_lock_free);
  static_assert(std::atomic<std::uint64_t>::is_always_lock_free);

 public:
  /// Publish one item or count a rejected attempt. Never wait for space.
  bool try_push(const T& item) noexcept {
    const auto tail = tail_.load(std::memory_order_relaxed);
    if (tail - head_.load(std::memory_order_acquire) >= Capacity) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    buffer_[tail & (Capacity - 1)] = item;
    tail_.store(tail + 1, std::memory_order_release);
    return true;
  }
  /// Copy a published item before releasing its slot for reuse.
  bool try_pop(T& out) noexcept {
    const auto head = head_.load(std::memory_order_relaxed);
    if (head == tail_.load(std::memory_order_acquire))
      return false;
    out = buffer_[head & (Capacity - 1)];
    head_.store(head + 1, std::memory_order_release);
    return true;
  }
  /// Number of rejected pushes since reset.
  std::uint64_t dropped_count() const noexcept { return dropped_.load(std::memory_order_relaxed); }
  /// Diagnostic snapshot only. Concurrent movement may make it stale.
  std::size_t size_approx() const noexcept {
    const auto head = head_.load(std::memory_order_acquire);
    const auto size = tail_.load(std::memory_order_acquire) - head;
    return size > Capacity ? Capacity : size;
  }
  /// Both producer and consumer must be stopped.
  void reset() noexcept {
    head_.store(0, std::memory_order_relaxed);
    tail_.store(0, std::memory_order_relaxed);
    dropped_.store(0, std::memory_order_relaxed);
  }

 private:
  alignas(64) std::atomic<std::size_t> head_{0};
  alignas(64) std::atomic<std::size_t> tail_{0};
  alignas(64) std::atomic<std::uint64_t> dropped_{0};
  alignas(64) std::array<T, Capacity> buffer_{};
};
}  // namespace robostack::hw_can
