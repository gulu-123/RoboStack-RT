#define ROBOSTACK_GUARD_IMPL
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "robostack_rt_guard/rt_guard.h"

#define EXPORT extern "C" __attribute__((visibility("default")))
namespace {
using Counter = std::atomic<uint64_t>;
static_assert(Counter::is_always_lock_free);
Counter entries{}, total{}, allocations{}, releases{}, mappings{}, io{};
struct Event {
  const char* op;
  size_t size;
  void* caller;
};
Event events[64]{};
bool abort_on_error;
thread_local int g_rt_depth __attribute__((tls_model("initial-exec"))) = 0;
thread_local bool busy __attribute__((tls_model("initial-exec"))) = false;
alignas(16) unsigned char g_bootstrap_pool[65536];
size_t used;
pthread_once_t once = PTHREAD_ONCE_INIT;
// clang-format off
#define FUNCTIONS(X) \
  X(malloc) X(calloc) X(realloc) X(free) X(posix_memalign) \
  X(aligned_alloc) X(mmap) X(munmap) X(open) X(openat)
// clang-format on
#define DECLARE(fn) decltype(&::fn) real_##fn;
FUNCTIONS(DECLARE)

thread_local bool resolving __attribute__((tls_model("initial-exec"))) = false;

void resolve() {
  busy = resolving = true;
#define LOAD(fn)                                                            \
  real_##fn = reinterpret_cast<decltype(real_##fn)>(dlsym(RTLD_NEXT, #fn)); \
  if (!real_##fn)                                                           \
    _exit(127);
  FUNCTIONS(LOAD)
  const char* value = getenv("ROBOSTACK_RT_GUARD_ABORT");
  abort_on_error = value && strcmp(value, "1") == 0;
  busy = resolving = false;
}

bool bootstrap(const void* p) {
  const auto addr = reinterpret_cast<uintptr_t>(p);
  return addr - reinterpret_cast<uintptr_t>(g_bootstrap_pool) < sizeof(g_bootstrap_pool);
}

// Only the pthread_once resolver can allocate from this zero-initialized pool.
void* early(size_t n) {
  if (sizeof(g_bootstrap_pool) - used < 16 || n > sizeof(g_bootstrap_pool) - used - 16) {
    errno = ENOMEM;
    return nullptr;
  }
  auto* p = g_bootstrap_pool + used + 16;
  memcpy(p - 16, &n, sizeof(n));
  used += 16 + ((n + 15) & ~size_t{15});
  return p;
}

void record(Counter& count, const char* op, size_t size, void* caller) {
  count.fetch_add(1, std::memory_order_relaxed);
  const auto i = total.fetch_add(1, std::memory_order_relaxed);
  if (i < 64)
    events[i] = {op, size, caller};
  if (abort_on_error) {
    constexpr char msg[] = "RT Guard: prohibited operation\n";
    const auto ignored = ::write(STDERR_FILENO, msg, sizeof(msg) - 1);
    (void)ignored;
    _exit(134);
  }
}

struct Hook {
  bool nested = busy;
  Hook(Counter& count, const char* op, size_t size, void* caller) {
    if (nested)
      return;
    pthread_once(&once, resolve);
    busy = true;
    if (g_rt_depth > 0)
      record(count, op, size, caller);
  }
  ~Hook() { busy = nested; }
};
#define CHECK(counter, op, size) Hook hook(counter, #op, size, __builtin_return_address(0))
}  // namespace

EXPORT void robostack_rt_guard_enter() {
  ++g_rt_depth;
  entries.fetch_add(1, std::memory_order_relaxed);
}
EXPORT void robostack_rt_guard_exit() {
  --g_rt_depth;
}
EXPORT void robostack_rt_guard_reset() {
  total = 0;
  allocations = 0;
  releases = 0;
  mappings = 0;
  io = 0;
  entries = 0;
}
EXPORT RobostackRtGuardSummary robostack_rt_guard_summary() {
  return {total.load(),    allocations.load(), releases.load(),
          mappings.load(), io.load(),          entries.load()};
}

EXPORT void* malloc(size_t n) noexcept {
  CHECK(allocations, malloc, n);
  return resolving ? early(n) : real_malloc(n);
}
EXPORT void* calloc(size_t n, size_t size) noexcept {
  size_t bytes;
  const bool overflow = __builtin_mul_overflow(n, size, &bytes);
  CHECK(allocations, calloc, overflow ? SIZE_MAX : bytes);
  if (overflow) {
    errno = ENOMEM;
    return nullptr;
  }
  return resolving ? early(bytes) : real_calloc(n, size);
}
EXPORT void free(void* p) noexcept {
  CHECK(releases, free, 0);
  if (!bootstrap(p) && real_free)
    real_free(p);
}
EXPORT void* realloc(void* p, size_t n) noexcept {
  CHECK(allocations, realloc, n);
  if (bootstrap(p)) {
    size_t old;
    memcpy(&old, static_cast<unsigned char*>(p) - 16, sizeof(old));
    void* q = resolving ? early(n) : real_malloc(n);
    if (q)
      memcpy(q, p, n < old ? n : old);
    return q;
  }
  if (!real_realloc) {
    if (!p)
      return early(n);
    errno = ENOMEM;
    return nullptr;
  }
  return real_realloc(p, n);
}
EXPORT int posix_memalign(void** p, size_t alignment, size_t n) noexcept {
  CHECK(allocations, posix_memalign, n);
  return real_posix_memalign(p, alignment, n);
}
EXPORT void* aligned_alloc(size_t alignment, size_t n) noexcept {
  CHECK(allocations, aligned_alloc, n);
  return real_aligned_alloc(alignment, n);
}
EXPORT void* mmap(void* a, size_t n, int prot, int flags, int fd, off_t offset) noexcept {
  CHECK(mappings, mmap, n);
  return real_mmap(a, n, prot, flags, fd, offset);
}
EXPORT int munmap(void* a, size_t n) noexcept {
  CHECK(mappings, munmap, n);
  return real_munmap(a, n);
}
EXPORT int open(const char* path, int flags, ...) {
  CHECK(io, open, 0);
  if (!__OPEN_NEEDS_MODE(flags))
    return real_open(path, flags);
  va_list ap;
  va_start(ap, flags);
  mode_t mode = va_arg(ap, mode_t);
  va_end(ap);
  return real_open(path, flags, mode);
}
EXPORT int openat(int fd, const char* path, int flags, ...) {
  CHECK(io, openat, 0);
  if (!__OPEN_NEEDS_MODE(flags))
    return real_openat(fd, path, flags);
  va_list ap;
  va_start(ap, flags);
  mode_t mode = va_arg(ap, mode_t);
  va_end(ap);
  return real_openat(fd, path, flags, mode);
}

__attribute__((destructor)) static void report() {
  const char* path = getenv("ROBOSTACK_RT_GUARD_REPORT_PATH");
  if (!path || !*path)
    return;
  FILE* f = fopen(path, "w");
  if (!f)
    return;
  const auto s = robostack_rt_guard_summary();
  fprintf(f,
          "{\"total_violations\":%lu,\"malloc_violations\":%lu,\"free_violations\":%lu,"
          "\"mmap_violations\":%lu,\"io_violations\":%lu,\"guarded_entries\":%lu,\"events\":[",
          s.total_violations, s.malloc_violations, s.free_violations, s.mmap_violations,
          s.io_violations, s.guarded_entries);
  for (size_t i = 0; i < s.total_violations && i < 64; ++i) {
    const auto& e = events[i];
    fprintf(f, "%s{\"op\":\"%s\",\"size\":%zu,\"caller_rip\":\"%p\"}", i ? "," : "", e.op, e.size,
            e.caller);
  }
  fputs("]}\n", f);
  fclose(f);
}
