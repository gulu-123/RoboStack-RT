#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <charconv>
#include <cinttypes>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>

#include "robostack_motor_sim/can_fd_socket.hpp"
#include "robostack_motor_sim/motor_sim_core.hpp"
#include "robostack_motor_sim/rt_config.hpp"
#include "robostack_protocol/codec.hpp"
#include "robostack_rt_guard/rt_guard_scope.hpp"
#include "robostack_rt_guard/rt_rusage_probe.hpp"

namespace robostack::motor_sim {
namespace {

constexpr std::uint64_t kNsPerSecond = 1'000'000'000;
constexpr std::uint64_t kNsPerMs = 1'000'000;
constexpr unsigned kMaxRxPerCycle = 64;

volatile std::sig_atomic_t g_stop_requested = 0;

struct Options {
  std::string interface = "vcan0";
  std::uint32_t rate_hz = 500;
  const char* rusage_out = std::getenv("ROBOSTACK_SIM_RUSAGE_PATH");
  SimConfig config{};
  RtConfig rt{};
};

struct RunStats {
  std::uint64_t cycles = 0;
  std::uint64_t received_commands = 0;
  std::uint64_t sent_feedback = 0;
  std::uint64_t triggered_emcy = 0;
};

enum class ParseResult { kOk, kHelp, kError };

void request_stop(int) noexcept {
  g_stop_requested = 1;
}

bool nonzero_uint(const char* input, std::uint32_t& value) noexcept {
  const char* end = input + std::strlen(input);
  const auto result = std::from_chars(input, end, value);
  return result.ec == std::errc{} && result.ptr == end && value != 0;
}

bool positive_double(const char* input, double& value) noexcept {
  char* end = nullptr;
  errno = 0;
  value = std::strtod(input, &end);
  return errno == 0 && end != input && *end == '\0' && std::isfinite(value) && value > 0.0;
}

ParseResult parse_args(int argc, char** argv, Options& options) {
  for (int i = 1; i < argc; ++i) {
    const std::string_view option(argv[i]);
    if (option == "--help") {
      return ParseResult::kHelp;
    }
    if (option == "--mlock") {
      options.rt.lock_memory = true;
      continue;
    }
    if (i + 1 == argc) {
      return ParseResult::kError;
    }
    const char* value = argv[++i];
    if (option == "--rusage-out" && *value) {
      options.rusage_out = value;
      continue;
    }
    if (option == "--interface" && *value != '\0') {
      options.interface = value;
      continue;
    }
    const bool valid =
        (option == "--rate" && nonzero_uint(value, options.rate_hz) &&
         options.rate_hz <= kNsPerSecond) ||
        (option == "--tau" && positive_double(value, options.config.tau_sec)) ||
        (option == "--max-vel" && positive_double(value, options.config.max_vel_rad_s)) ||
        (option == "--watchdog-ms" && nonzero_uint(value, options.config.watchdog_timeout_ms)) ||
        (option == "--rt-prio" && parse_rt_priority(value, options.rt.priority)) ||
        (option == "--cpu-core" &&
         parse_cpu_core(value, ::sysconf(_SC_NPROCESSORS_ONLN), options.rt.cpu_core));
    if (!valid) {
      return ParseResult::kError;
    }
  }
  return ParseResult::kOk;
}

void print_usage(FILE* output, const char* program) {
  std::fprintf(output,
               "Usage: %s [--interface vcan0] [--rate 500] [--tau 0.05]\n"
               "       [--max-vel 20.0] [--watchdog-ms 50] [--help]\n"
               "       [--rusage-out PATH] [--mlock] [--rt-prio 1..99] [--cpu-core CORE]\n",
               program);
}

bool monotonic_ns(std::uint64_t& result) noexcept {
  timespec now{};
  if (::clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
    return false;
  }
  result = static_cast<std::uint64_t>(now.tv_sec) * kNsPerSecond +
           static_cast<std::uint64_t>(now.tv_nsec);
  return true;
}

using Payload = std::array<std::uint8_t, protocol::kMaxFrameLength>;

template <typename T>
IoStatus send(CanFdSocket& socket, std::uint16_t id, const T& msg,
              std::uint8_t (*encode)(const T&, Payload&) noexcept) noexcept {
  Payload payload{};
  const auto len = encode(msg, payload);
  return len == 0 ? IoStatus::kError : socket.write_frame(id, payload, len);
}

int run_loop(CanFdSocket& socket, MotorSimCore& sim, std::uint64_t next_wakeup,
             std::uint64_t period_ns, RunStats& stats, RtRusageProbe* probe) noexcept {
  while (!g_stop_requested) {
    std::uint64_t now_ns;
    {
      RtGuardScope rt_guard;
      if (!monotonic_ns(now_ns)) {
        return errno;
      }
      const auto now_ms = now_ns / kNsPerMs;
      canfd_frame rx{};
      for (unsigned i = 0; i < kMaxRxPerCycle && !g_stop_requested; ++i) {
        if (socket.read_frame(rx) != IoStatus::kOk) {
          break;
        }
        // CAN_SFF_MASK alone also matches EFF and RTR frames with the same low bits.
        if (rx.can_id == protocol::kRpdoCmdCanId) {
          sim.on_rpdo_frame(rx.data, rx.len, now_ms);
          ++stats.received_commands;
        }
      }
      const auto output = sim.step(now_ms);
      ++stats.cycles;
      if (send(socket, protocol::kTpdoFbCanId, output.feedback, protocol::encode_tpdo_fb) ==
          IoStatus::kOk) {
        ++stats.sent_feedback;
      }
      if (output.emit_emcy) {
        ++stats.triggered_emcy;
        send(socket, protocol::kEmcyCanId, output.emcy, protocol::encode_emcy);
      }
      if (output.emit_heartbeat) {
        send(socket, protocol::kHeartbeatCanId, output.heartbeat, protocol::encode_heartbeat);
      }
    }
    if (probe && stats.cycles == 500)
      probe->start();
    next_wakeup += period_ns;
    if (!monotonic_ns(now_ns)) {
      return errno;
    }
    if (now_ns > next_wakeup && now_ns - next_wakeup > period_ns) {
      next_wakeup = now_ns + period_ns;
    }
    const timespec deadline{static_cast<time_t>(next_wakeup / kNsPerSecond),
                            static_cast<long>(next_wakeup % kNsPerSecond)};
    int result;
    do {
      result = ::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr);
    } while (result == EINTR && !g_stop_requested);
    if (result != 0 && result != EINTR) {
      return result;
    }
  }
  return 0;
}

int run(int argc, char** argv) {
  Options options{};
  const auto parse = parse_args(argc, argv, options);
  if (parse != ParseResult::kOk) {
    print_usage(parse == ParseResult::kHelp ? stdout : stderr, argv[0]);
    return parse == ParseResult::kHelp ? EXIT_SUCCESS : EXIT_FAILURE;
  }

  struct sigaction action {};
  action.sa_handler = request_stop;
  ::sigemptyset(&action.sa_mask);
  if (::sigaction(SIGINT, &action, nullptr) != 0 || ::sigaction(SIGTERM, &action, nullptr) != 0) {
    std::perror("sigaction");
    return EXIT_FAILURE;
  }

  CanFdSocket socket;
  if (!socket.open(options.interface)) {
    std::perror("SocketCAN open");
    return EXIT_FAILURE;
  }
  const auto rt_result = apply_rt_config(options.rt);
  if (rt_result.error != 0) {
    std::fprintf(stderr, "Realtime setup failed at %s: %s\n", rt_result.operation,
                 std::strerror(rt_result.error));
    if (rt_result.error == EPERM || rt_result.error == EACCES || rt_result.error == ENOMEM) {
      std::fputs(
          "Check rtprio and memlock in /etc/security/limits.d/ "
          "(sudo ./scripts/setup_rt_limits.sh), then log in again, "
          "or run with sudo.\n",
          stderr);
    }
    return EXIT_FAILURE;
  }
  std::uint64_t start_ns;
  if (!monotonic_ns(start_ns)) {
    std::perror("clock_gettime");
    return EXIT_FAILURE;
  }

  const auto period_ns = kNsPerSecond / options.rate_hz;
  options.config.dt_sec = static_cast<double>(period_ns) / kNsPerSecond;
  MotorSimCore sim(options.config, start_ns / kNsPerMs);
  const protocol::Heartbeat boot{protocol::NodeState::kBootup, 0};
  if (send(socket, protocol::kHeartbeatCanId, boot, protocol::encode_heartbeat) != IoStatus::kOk) {
    std::fprintf(stderr, "Could not send the boot heartbeat on %s\n", options.interface.c_str());
    return EXIT_FAILURE;
  }
  std::printf("Motor simulator: interface=%s rate=%" PRIu32
              " Hz tau=%g s max_vel=%g rad/s watchdog=%" PRIu32 " ms\n",
              options.interface.c_str(), options.rate_hz, options.config.tau_sec,
              options.config.max_vel_rad_s, options.config.watchdog_timeout_ms);

  RunStats stats{};
  RtRusageProbe probe;
  const int error =
      run_loop(socket, sim, start_ns, period_ns, stats, options.rusage_out ? &probe : nullptr);
  if (options.rusage_out) {
    probe.finish();
    if (!probe.save(options.rusage_out)) {
      std::fprintf(stderr, "Incomplete simulator rusage report\n");
      return EXIT_FAILURE;
    }
  }
  std::printf("Motor simulator stopped: cycles=%" PRIu64 " rx_commands=%" PRIu64
              " tx_feedback=%" PRIu64 " emcy=%" PRIu64 "\n",
              stats.cycles, stats.received_commands, stats.sent_feedback, stats.triggered_emcy);
  if (error != 0) {
    std::fprintf(stderr, "Monotonic timer failed: %s\n", std::strerror(error));
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}

}  // namespace
}  // namespace robostack::motor_sim

int main(int argc, char** argv) {
  return robostack::motor_sim::run(argc, argv);
}
