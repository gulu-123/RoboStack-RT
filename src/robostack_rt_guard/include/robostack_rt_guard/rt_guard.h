#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
  uint64_t total_violations, malloc_violations, free_violations, mmap_violations;
  uint64_t io_violations, guarded_entries;
} RobostackRtGuardSummary;
#ifdef ROBOSTACK_GUARD_IMPL
#define RT_API __attribute__((visibility("default")))
#else
#define RT_API __attribute__((weak, visibility("default")))
#endif
/** Begin a guarded region on this thread. */
RT_API void robostack_rt_guard_enter(void);
/** Leave the innermost guarded region. */
RT_API void robostack_rt_guard_exit(void);
/** Reset counters while all guarded threads are idle. */
RT_API void robostack_rt_guard_reset(void);
/** Read process-wide counters. */
RT_API RobostackRtGuardSummary robostack_rt_guard_summary(void);
#undef RT_API
#ifdef __cplusplus
}
#endif
