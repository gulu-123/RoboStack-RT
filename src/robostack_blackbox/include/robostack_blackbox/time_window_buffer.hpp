#pragma once
#include <cstdint>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <utility>
namespace robostack::blackbox {
// 500 Hz joint states plus 20 Hz commands over 15 seconds, with burst headroom.
constexpr std::size_t kRosCapacity = 16384;
using Ns = std::int64_t;
constexpr Ns kSecond = 1000000000LL;
/// Bounded FIFO. Supply nondecreasing stamps from a single clock domain.
template <class T>
class TimeWindowBuffer {
 public:
  using Rows = std::deque<std::pair<Ns, T>>;
  /// Bound history by elapsed nanoseconds and count.
  TimeWindowBuffer(Ns window, std::size_t capacity) : window_(window), capacity_(capacity) {
    if (window < 0 || !capacity)
      throw std::invalid_argument("invalid history limits");
  }
  /// Hold the left edge while collecting the post-trigger tail.
  void freeze(Ns trigger) {
    std::lock_guard<std::mutex> lock(mutex_);
    frozen_ = true;
    start_ = trigger - window_;
    trim(start_);
  }
  /// Insert one item, dropping oldest entries on pressure.
  void push(Ns stamp, T item) {
    std::lock_guard<std::mutex> lock(mutex_);
    trim(frozen_ ? start_ : stamp - window_);
    if (rows_.size() == capacity_) {
      rows_.pop_front();
      ++drops_;
    }
    rows_.emplace_back(stamp, std::move(item));
  }
  /// Detach storage without copying message payloads.
  Rows take(Ns end) {
    std::lock_guard<std::mutex> lock(mutex_);
    while (!rows_.empty() && rows_.back().first > end)
      rows_.pop_back();
    Rows out;
    out.swap(rows_);
    frozen_ = false;
    return out;
  }
  /// Cumulative evictions caused by count rather than age.
  std::size_t drops() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return drops_;
  }

 private:
  void trim(Ns limit) {
    while (!rows_.empty() && rows_.front().first < limit)
      rows_.pop_front();
  }
  mutable std::mutex mutex_;
  Rows rows_;
  Ns window_, start_ = 0;
  std::size_t capacity_, drops_ = 0;
  bool frozen_ = false;
};

enum class Phase { Idle, PostTrigger, Dumping, Cooldown };
/// Single executor owns the trigger transitions.
class Gate {
 public:
  /// Configure tail and cooldown in nanoseconds.
  Gate(Ns tail, Ns cooldown) : tail_(tail), cooldown_(cooldown) {}
  /// Accept only the first fault in an idle period.
  bool trigger(Ns now) {
    if (phase_ != Phase::Idle)
      return false;
    phase_ = Phase::PostTrigger;
    deadline_ = now + tail_;
    return true;
  }
  /// Start a single dump after the tail.
  bool begin_dump(Ns now) {
    if (phase_ != Phase::PostTrigger || now < deadline_)
      return false;
    phase_ = Phase::Dumping;
    return true;
  }
  /// Cool down even on writer failure.
  void finish(Ns now) {
    if (phase_ == Phase::Dumping) {
      phase_ = Phase::Cooldown;
      deadline_ = now + cooldown_;
    }
  }
  /// Re-arm when the cooldown has elapsed.
  bool rearm(Ns now) {
    if (phase_ != Phase::Cooldown || now < deadline_)
      return false;
    phase_ = Phase::Idle;
    return true;
  }

 private:
  Phase phase_ = Phase::Idle;
  Ns tail_, cooldown_, deadline_ = 0;
};
}  // namespace robostack::blackbox
