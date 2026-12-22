#include "robostack_hw_can/tx_trace_logger.hpp"

#include <sched.h>
#include <sys/resource.h>

#include <chrono>
#include <cinttypes>
#include <new>
#include <thread>

namespace robostack::hw_can {
std::unique_ptr<TxTraceLogger> TxTraceLogger::open(const char* path) noexcept {
  if (!path || !*path)
    return nullptr;
  std::unique_ptr<TxTraceLogger> log(new (std::nothrow) TxTraceLogger);
  if (!log)
    return nullptr;
  log->file_ = std::fopen(path, "w");
  if (!log->file_ || std::fputs("seq,t_before_ns,t_after_ns,call_us,send_ok\n", log->file_) < 0 ||
      std::fflush(log->file_) != 0)
    return nullptr;
  pthread_attr_t attr;
  if (pthread_attr_init(&attr) != 0)
    return nullptr;
  const sched_param param{};
  // Set policy before creation so even a FIFO caller cannot start a FIFO writer.
  log->started_ = pthread_attr_setschedpolicy(&attr, SCHED_OTHER) == 0 &&
                  pthread_attr_setschedparam(&attr, &param) == 0 &&
                  pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED) == 0 &&
                  pthread_create(&log->worker_, &attr, run, log.get()) == 0;
  pthread_attr_destroy(&attr);
  if (!log->started_)
    return nullptr;
  return log;
}

void* TxTraceLogger::run(void* context) noexcept {
  auto& log = *static_cast<TxTraceLogger*>(context);
  // Linux nice values are per thread. Never raise an inherited nice priority.
  if (getpriority(PRIO_PROCESS, 0) < 5)
    setpriority(PRIO_PROCESS, 0, 5);
  while (!log.stop_.load(std::memory_order_acquire)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    log.drain();
  }
  return nullptr;
}

void TxTraceLogger::drain() noexcept {
  TxTraceRecord row{};
  while (queue_.try_pop(row)) {
    const auto ns = row.t_after_ns >= row.t_before_ns ? row.t_after_ns - row.t_before_ns : 0;
    if (std::fprintf(file_, "%" PRIu32 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ".%03" PRIu64 ",%u\n",
                     row.seq, row.t_before_ns, row.t_after_ns, ns / 1000, ns % 1000,
                     static_cast<unsigned>(row.send_ok)) < 0)
      failed_ = true;
    else
      ++written_;
  }
}

TxTraceLogger::~TxTraceLogger() noexcept {
  if (!file_)
    return;
  if (started_) {
    stop_.store(true, std::memory_order_release);
    pthread_join(worker_, nullptr);
    drain();
  }
  if (std::fflush(file_) != 0)
    failed_ = true;
  if (std::fclose(file_) != 0)
    failed_ = true;
  if (started_)
    std::fprintf(stderr, "RoboTrace written=%" PRIu64 " dropped_count=%" PRIu64 " io_error=%d\n",
                 written_, queue_.dropped_count(), failed_ ? 1 : 0);
}
}  // namespace robostack::hw_can
