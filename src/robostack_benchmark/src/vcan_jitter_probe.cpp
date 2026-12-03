#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "robostack_benchmark/jitter_stats.hpp"

namespace robostack::benchmark {
namespace {

constexpr std::uint64_t kNsPerSecond = 1'000'000'000;
constexpr int kReceiveBuffer = 4 * 1024 * 1024;

struct Options {
  std::string interface = "vcan0";
  std::string output;
  std::uint32_t can_id = 0x101;
  double rate = 500.0;
  std::size_t warmup = 1000;
  std::size_t samples = 100000;
  double timeout_sec = 10.0;
};

class SocketFd {
 public:
  explicit SocketFd(int fd) noexcept : fd_(fd) {}
  ~SocketFd() {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }
  SocketFd(const SocketFd&) = delete;
  SocketFd& operator=(const SocketFd&) = delete;
  int get() const noexcept { return fd_; }

 private:
  int fd_;
};

[[noreturn]] void syscall_error(const char* operation) {
  const int error = errno;
  throw std::runtime_error(std::string(operation) + ": " + std::strerror(error));
}

template <typename T>
bool number(std::string_view text, T& value, int base = 10) noexcept {
  if (text.empty()) {
    return false;
  }
  const auto* end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value, base);
  return result.ec == std::errc{} && result.ptr == end;
}

bool positive(std::string_view text, double& value) noexcept {
  if (text.empty()) {
    return false;
  }
  const auto* end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value);
  return result.ec == std::errc{} && result.ptr == end && std::isfinite(value) && value > 0;
}

bool parse(int argc, char** argv, Options& options) {
  for (int index = 1; index + 1 < argc; index += 2) {
    const std::string_view key(argv[index]);
    std::string_view value(argv[index + 1]);
    if (key == "--interface" && !value.empty()) {
      options.interface = value;
    } else if (key == "--out" && !value.empty()) {
      options.output = value;
    } else if (key == "--can-id") {
      if (value.substr(0, 2) == "0x" || value.substr(0, 2) == "0X") {
        value.remove_prefix(2);
      }
      if (!number(value, options.can_id, 16) || options.can_id > CAN_SFF_MASK) {
        return false;
      }
    } else if (!(key == "--rate" && positive(value, options.rate)) &&
               !(key == "--warmup" && number(value, options.warmup)) &&
               !(key == "--samples" && number(value, options.samples) && options.samples > 0) &&
               !(key == "--timeout-sec" && positive(value, options.timeout_sec) &&
                 options.timeout_sec <= std::numeric_limits<int>::max())) {
      return false;
    }
  }
  return argc % 2 == 1 && !options.output.empty() && std::isfinite(1'000'000.0 / options.rate);
}

void usage(std::ostream& stream) {
  stream << "Usage: vcan_jitter_probe --out PATH [--interface vcan0] [--can-id 0x101]\n"
            "       [--rate 500] [--warmup 1000] [--samples 100000] [--timeout-sec 10]\n";
}

template <typename T>
void configure(int fd, int level, int option, const T& value, const char* name) {
  if (::setsockopt(fd, level, option, &value, sizeof(value)) != 0) {
    syscall_error(name);
  }
}

void bind_socket(int fd, const Options& options) {
  const int enabled = 1;
  const auto timeout_us = static_cast<std::int64_t>(std::ceil(options.timeout_sec * 1'000'000));
  const timeval timeout{static_cast<time_t>(timeout_us / 1'000'000),
                        static_cast<suseconds_t>(timeout_us % 1'000'000)};
  const can_filter filter{options.can_id, CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG};
  configure(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, enabled, "CAN_RAW_FD_FRAMES");
  configure(fd, SOL_CAN_RAW, CAN_RAW_FILTER, filter, "CAN_RAW_FILTER");
  configure(fd, SOL_SOCKET, SO_TIMESTAMPNS, enabled, "SO_TIMESTAMPNS");
  configure(fd, SOL_SOCKET, SO_RXQ_OVFL, enabled, "SO_RXQ_OVFL");
  configure(fd, SOL_SOCKET, SO_RCVBUF, kReceiveBuffer, "SO_RCVBUF");
  configure(fd, SOL_SOCKET, SO_RCVTIMEO, timeout, "SO_RCVTIMEO");
  const unsigned ifindex = ::if_nametoindex(options.interface.c_str());
  if (!ifindex) {
    syscall_error("if_nametoindex");
  }
  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = static_cast<int>(ifindex);
  if (::bind(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
    syscall_error("bind");
  }
}

struct Observation {
  std::uint32_t seq;
  std::uint64_t stamp;
};

const char* observation(int fd, const Options& options, Observation& out) noexcept {
  using Clock = std::chrono::steady_clock;
  const auto started = Clock::now();
  do {
    canfd_frame frame{};
    iovec buffer{&frame, sizeof(frame)};
    alignas(cmsghdr)
        std::array<unsigned char, CMSG_SPACE(sizeof(timespec)) + CMSG_SPACE(sizeof(std::uint32_t))>
            control{};
    msghdr message{};
    message.msg_iov = &buffer;
    message.msg_iovlen = 1;
    message.msg_control = control.data();
    message.msg_controllen = control.size();
    const auto bytes = ::recvmsg(fd, &message, 0);
    if (bytes < 0) {
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        return "timed out waiting for a valid CAN FD frame";
      }
      return "recvmsg failed";
    }
    if ((message.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) != 0) {
      return "SocketCAN frame or ancillary data was truncated";
    }

    timespec timestamp{};
    bool has_timestamp = false;
    for (auto* cmsg = CMSG_FIRSTHDR(&message); cmsg; cmsg = CMSG_NXTHDR(&message, cmsg)) {
      if (cmsg->cmsg_level != SOL_SOCKET) {
        continue;
      }
      if (cmsg->cmsg_type == SCM_TIMESTAMPNS && cmsg->cmsg_len >= CMSG_LEN(sizeof(timestamp))) {
        std::memcpy(&timestamp, CMSG_DATA(cmsg), sizeof(timestamp));
        has_timestamp = true;
      }
      if (cmsg->cmsg_type == SO_RXQ_OVFL && cmsg->cmsg_len >= CMSG_LEN(sizeof(std::uint32_t))) {
        std::uint32_t drops = 0;
        std::memcpy(&drops, CMSG_DATA(cmsg), sizeof(drops));
        if (drops != 0) {
          return "probe socket receive queue overflowed";
        }
      }
    }
    if (bytes != static_cast<ssize_t>(CANFD_MTU) || frame.can_id != options.can_id ||
        frame.len < 4 || frame.len > CANFD_MAX_DLEN) {
      continue;
    }
    if (!has_timestamp || timestamp.tv_sec < 0 || timestamp.tv_nsec < 0 ||
        static_cast<std::uint64_t>(timestamp.tv_nsec) >= kNsPerSecond) {
      return "missing or invalid SCM_TIMESTAMPNS";
    }
    out = {static_cast<std::uint32_t>(frame.data[0]) |
               (static_cast<std::uint32_t>(frame.data[1]) << 8U) |
               (static_cast<std::uint32_t>(frame.data[2]) << 16U) |
               (static_cast<std::uint32_t>(frame.data[3]) << 24U),
           static_cast<std::uint64_t>(timestamp.tv_sec) * kNsPerSecond +
               static_cast<std::uint64_t>(timestamp.tv_nsec)};
    return nullptr;
  } while (std::chrono::duration<double>(Clock::now() - started).count() < options.timeout_sec);
  return "timed out waiting for a valid CAN FD frame";
}

const char* collect(int fd, const Options& options, std::vector<JitterSample>& samples) noexcept {
  Observation previous{};
  // The last warmup frame (or one extra anchor at warmup=0) starts the first interval.
  for (std::size_t i = 0; i < options.warmup || i == 0; ++i) {
    if (const char* error = observation(fd, options, previous)) {
      return error;
    }
  }
  const auto target = 1'000'000.0 / options.rate;
  for (auto& sample : samples) {
    Observation current{};
    if (const char* error = observation(fd, options, current)) {
      return error;
    }
    if (current.stamp < previous.stamp) {
      return "kernel realtime timestamps moved backwards";
    }
    const auto dt_us = static_cast<double>(current.stamp - previous.stamp) / 1000.0;
    sample = {current.seq, current.seq - previous.seq - 1U, current.stamp, dt_us,
              std::abs(dt_us - target)};
    previous = current;
  }
  return nullptr;
}

void write_csv(const std::string& path, const std::vector<JitterSample>& samples) {
  std::ofstream output;
  output.exceptions(std::ios::badbit | std::ios::failbit);
  output.open(path);
  output << "sample_idx,seq,seq_gap,timestamp_ns,dt_us,jitter_us\n" << std::setprecision(17);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const auto& sample = samples[i];
    output << i << ',' << sample.seq << ',' << sample.seq_gap << ',' << sample.timestamp_ns << ','
           << sample.dt_us << ',' << sample.jitter_us << '\n';
  }
  output.close();
}

void print_summary(const JitterSummary& summary) {
  std::cout << std::setprecision(17) << "{\"sample_count\":" << summary.sample_count
            << ",\"seq_gaps\":" << summary.seq_gaps
            << ",\"overrun_count\":" << summary.overrun_count
            << ",\"mean_dt_us\":" << summary.mean_dt_us
            << ",\"p50_jitter_us\":" << summary.p50_jitter_us
            << ",\"p90_jitter_us\":" << summary.p90_jitter_us
            << ",\"p99_jitter_us\":" << summary.p99_jitter_us
            << ",\"p999_jitter_us\":" << summary.p999_jitter_us
            << ",\"max_jitter_us\":" << summary.max_jitter_us << "}\n";
}

int run(int argc, char** argv) {
  if (argc == 2 && std::string_view(argv[1]) == "--help") {
    usage(std::cout);
    return 0;
  }
  Options options;
  if (!parse(argc, argv, options)) {
    usage(std::cerr);
    return 2;
  }
  std::vector<JitterSample> samples;
  samples.reserve(options.samples);
  samples.resize(options.samples);
  {
    SocketFd socket(::socket(PF_CAN, SOCK_RAW, CAN_RAW));
    if (socket.get() < 0) {
      syscall_error("socket");
    }
    bind_socket(socket.get(), options);
    if (const char* error = collect(socket.get(), options, samples)) {
      std::cerr << error << '\n';
      return 1;
    }
  }

  write_csv(options.output, samples);
  print_summary(compute_jitter_summary(samples, 1'000'000.0 / options.rate));
  return 0;
}

}  // namespace
}  // namespace robostack::benchmark

int main(int argc, char** argv) {
  try {
    return robostack::benchmark::run(argc, argv);
  } catch (const std::exception& error) {
    std::cerr << "vcan_jitter_probe: " << error.what() << '\n';
    return 1;
  }
}
