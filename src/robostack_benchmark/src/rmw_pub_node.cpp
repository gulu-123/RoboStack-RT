#include <time.h>

#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/byte_multi_array.hpp"

namespace robostack::benchmark {
namespace {

void write_u64(std::uint8_t* data, std::uint64_t value) noexcept {
  for (unsigned i = 0; i < 8; ++i) {
    data[i] = static_cast<std::uint8_t>(value >> (8U * i));
  }
}

int publish() {
  auto node = std::make_shared<rclcpp::Node>("rmw_pub_node");
  const auto topic = node->declare_parameter<std::string>("topic", "/robostack/rmw_bench");
  const auto bytes = node->declare_parameter<std::int64_t>("payload_bytes", 64);
  const auto rate = node->declare_parameter<std::int64_t>("rate_hz", 200);
  const auto total = node->declare_parameter<std::int64_t>("total_messages", 6000);
  if (bytes < 16 || rate <= 0 || rate > 1'000'000'000 || total <= 0) {
    throw std::invalid_argument("payload must be >= 16, with positive rate and message count");
  }

  const auto qos = rclcpp::QoS(10).reliable().durability_volatile();
  const auto publisher = node->create_publisher<std_msgs::msg::ByteMultiArray>(topic, qos);
  std_msgs::msg::ByteMultiArray message;
  message.data.resize(static_cast<std::size_t>(bytes), 0xA5);
  const auto discovery_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(12);
  while (rclcpp::ok() && publisher->get_subscription_count() == 0) {
    if (std::chrono::steady_clock::now() >= discovery_deadline) {
      throw std::runtime_error("no matched subscriber within 12 seconds");
    }
    rclcpp::sleep_for(std::chrono::milliseconds(10));
  }

  rclcpp::WallRate pacing(static_cast<double>(rate));
  for (std::int64_t seq = 0; seq < total && rclcpp::ok(); ++seq) {
    write_u64(message.data.data(), static_cast<std::uint64_t>(seq));
    timespec now{};
    if (::clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
      throw std::runtime_error("CLOCK_MONOTONIC failed");
    }
    const auto stamp = static_cast<std::uint64_t>(now.tv_sec) * 1'000'000'000U +
                       static_cast<std::uint64_t>(now.tv_nsec);
    write_u64(message.data.data() + 8, stamp);
    publisher->publish(message);
    if (seq + 1 < total) {
      pacing.sleep();
    }
  }
  return rclcpp::ok() ? 0 : 1;
}

}  // namespace
}  // namespace robostack::benchmark

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int status = 1;
  try {
    status = robostack::benchmark::publish();
  } catch (const std::exception& error) {
    std::cerr << "rmw_pub_node: " << error.what() << '\n';
  }
  rclcpp::shutdown();
  return status;
}
