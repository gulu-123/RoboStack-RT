#include <time.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/byte_multi_array.hpp"

namespace robostack::benchmark {
namespace {

std::uint64_t read_u64(const std::uint8_t* data) noexcept {
  std::uint64_t value = 0;
  for (unsigned i = 0; i < 8; ++i) {
    value |= static_cast<std::uint64_t>(data[i]) << (8U * i);
  }
  return value;
}

struct Sample {
  std::uint64_t seq;
  std::uint64_t gap;
  double latency_us;
};

class Receiver : public rclcpp::Node {
 public:
  Receiver() : Node("rmw_sub_node") {
    const auto topic = declare_parameter<std::string>("topic", "/robostack/rmw_bench");
    const auto warmup = declare_parameter<std::int64_t>("warmup", 500);
    const auto samples = declare_parameter<std::int64_t>("samples", 5000);
    path_ = declare_parameter<std::string>("out_csv", "");
    if (warmup < 0 || samples <= 0 || path_.empty()) {
      throw std::invalid_argument("require non-negative warmup, positive samples, and out_csv");
    }
    warmup_ = static_cast<std::size_t>(warmup);
    target_ = static_cast<std::size_t>(samples);
    samples_.reserve(target_);
    const auto qos = rclcpp::QoS(10).reliable().durability_volatile();
    subscription_ = create_subscription<std_msgs::msg::ByteMultiArray>(
        topic, qos, [this](const std_msgs::msg::ByteMultiArray& message) { receive(message); });
  }

  bool done() const noexcept { return error_ != nullptr || samples_.size() == target_; }

  void finish() {
    if (error_ != nullptr) {
      throw std::runtime_error(error_);
    }
    if (samples_.size() != target_) {
      throw std::runtime_error("sampling stopped before reaching the requested count");
    }
    std::ofstream csv;
    csv.exceptions(std::ios::failbit | std::ios::badbit);
    csv.open(path_);
    csv << "sample_idx,seq,seq_gap,latency_us\n" << std::setprecision(17);
    std::vector<double> ordered;
    ordered.reserve(samples_.size());
    std::uint64_t gaps = 0;
    for (std::size_t i = 0; i < samples_.size(); ++i) {
      const auto& sample = samples_[i];
      csv << i << ',' << sample.seq << ',' << sample.gap << ',' << sample.latency_us << '\n';
      gaps += sample.gap;
      ordered.push_back(sample.latency_us);
    }
    csv.close();
    std::sort(ordered.begin(), ordered.end());
    const auto count = ordered.size();
    const auto percentile = [&](std::size_t permille) {
      const auto rank = (count / 1000) * permille + ((count % 1000) * permille + 999) / 1000;
      return ordered[rank - 1];
    };
    std::cout << std::setprecision(17) << "{\"sample_count\":" << count << ",\"seq_gaps\":" << gaps
              << ",\"p50_latency_us\":" << percentile(500)
              << ",\"p99_latency_us\":" << percentile(990)
              << ",\"p999_latency_us\":" << percentile(999)
              << ",\"max_latency_us\":" << ordered.back() << "}\n";
  }

 private:
  void receive(const std_msgs::msg::ByteMultiArray& message) noexcept {
    timespec now{};
    if (::clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
      error_ = "CLOCK_MONOTONIC failed";
      return;
    }
    if (done()) {
      return;
    }
    if (message.data.size() < 16) {
      error_ = "received a message shorter than the benchmark header";
      return;
    }
    const auto seq = read_u64(message.data.data());
    const auto sent = read_u64(message.data.data() + 8);
    const auto received = static_cast<std::uint64_t>(now.tv_sec) * 1'000'000'000U +
                          static_cast<std::uint64_t>(now.tv_nsec);
    if (sent == 0 || sent > received || (has_seq_ && seq <= previous_seq_)) {
      error_ = "invalid timestamp or non-increasing sequence";
      return;
    }
    const auto gap = has_seq_ ? seq - previous_seq_ - 1 : 0;
    previous_seq_ = seq;
    has_seq_ = true;
    if (warmup_ > 0) {
      --warmup_;
      return;
    }
    samples_.push_back({seq, gap, static_cast<double>(received - sent) / 1000.0});
  }

  rclcpp::Subscription<std_msgs::msg::ByteMultiArray>::SharedPtr subscription_;
  std::vector<Sample> samples_;
  std::string path_;
  std::size_t warmup_ = 0;
  std::size_t target_ = 0;
  std::uint64_t previous_seq_ = 0;
  bool has_seq_ = false;
  const char* error_ = nullptr;
};

int subscribe() {
  auto receiver = std::make_shared<Receiver>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(receiver);
  while (rclcpp::ok() && !receiver->done()) {
    executor.spin_once(std::chrono::milliseconds(100));
  }
  receiver->finish();
  return 0;
}

}  // namespace
}  // namespace robostack::benchmark

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int status = 1;
  try {
    status = robostack::benchmark::subscribe();
  } catch (const std::exception& error) {
    std::cerr << "rmw_sub_node: " << error.what() << '\n';
  }
  rclcpp::shutdown();
  return status;
}
