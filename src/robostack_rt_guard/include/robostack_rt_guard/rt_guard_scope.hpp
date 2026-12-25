#pragma once
#include "robostack_rt_guard/rt_guard.h"
namespace robostack {
/** @brief Optional, nestable per-thread guard. */
class RtGuardScope {
 public:
  RtGuardScope() noexcept {
    if (robostack_rt_guard_enter)
      robostack_rt_guard_enter();
  }
  ~RtGuardScope() noexcept {
    if (robostack_rt_guard_exit)
      robostack_rt_guard_exit();
  }
  RtGuardScope(const RtGuardScope&) = delete;
  RtGuardScope& operator=(const RtGuardScope&) = delete;
};
}  // namespace robostack
