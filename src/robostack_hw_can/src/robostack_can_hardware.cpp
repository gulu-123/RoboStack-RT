#include "robostack_hw_can/robostack_can_hardware.hpp"

#include <sys/mman.h>
#include <time.h>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robostack_protocol/codec.hpp"
#include "robostack_rt_guard/rt_guard_scope.hpp"

namespace robostack::hw_can {
namespace {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

constexpr std::size_t kMaxRxPerCycle = 64;
constexpr char kLoggerName[] = "RoboStackCanHardware";
using Payload = std::array<std::uint8_t, protocol::kMaxFrameLength>;

std::uint64_t monotonic_ns() noexcept {
  timespec ts{};
  if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
    return 0;
  return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL + ts.tv_nsec;
}

bool monotonic_ms(std::uint64_t& now_ms) noexcept {
  timespec time{};
  if (::clock_gettime(CLOCK_MONOTONIC, &time) != 0) {
    return false;
  }
  now_ms = static_cast<std::uint64_t>(time.tv_sec) * 1000U +
           static_cast<std::uint64_t>(time.tv_nsec) / 1'000'000U;
  return true;
}

template <typename T>
bool read_number(const hardware_interface::HardwareInfo& info, const char* name, T& value) {
  const auto found = info.hardware_parameters.find(name);
  if (found == info.hardware_parameters.end()) {
    return true;
  }
  const auto& text = found->second;
  const char* end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value);
  return result.ec == std::errc{} && result.ptr == end;
}

bool valid_joint(const hardware_interface::ComponentInfo& joint) {
  using hardware_interface::HW_IF_POSITION;
  using hardware_interface::HW_IF_VELOCITY;

  if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces.front().name != HW_IF_VELOCITY ||
      joint.state_interfaces.size() != 2) {
    return false;
  }
  const auto& first = joint.state_interfaces[0].name;
  const auto& second = joint.state_interfaces[1].name;
  return (first == HW_IF_POSITION && second == HW_IF_VELOCITY) ||
         (first == HW_IF_VELOCITY && second == HW_IF_POSITION);
}

template <typename T>
IoStatus send(CanFdSocket& socket, std::uint16_t id, const T& msg,
              std::uint8_t (*encode)(const T&, Payload&) noexcept) noexcept {
  Payload bytes{};
  const auto len = encode(msg, bytes);
  return len == 0 ? IoStatus::kError : socket.write_frame(id, bytes, len);
}

IoStatus send_rpdo(CanFdSocket& socket, const protocol::RpdoCmd& cmd) noexcept {
  return send(socket, protocol::kRpdoCmdCanId, cmd, protocol::encode_rpdo_cmd);
}

}  // namespace

CallbackReturn RoboStackCanHardware::on_init(const hardware_interface::HardwareInfo& info) {
  // Jazzy still supports the legacy fixed-storage interface exports.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const auto base_result = SystemInterface::on_init(info);
#pragma GCC diagnostic pop
  if (base_result != CallbackReturn::SUCCESS) {
    return base_result;
  }

  if (info_.joints.size() != hw_positions_.size() ||
      !std::all_of(info_.joints.begin(), info_.joints.end(), valid_joint) ||
      info_.joints[0].name == info_.joints[1].name) {
    RCLCPP_ERROR(
        rclcpp::get_logger(kLoggerName),
        "Expected two distinct wheel joints with velocity command and position/velocity state");
    return CallbackReturn::ERROR;
  }

  HwConfig config{};
  if (const auto parameter = info_.hardware_parameters.find("can_interface");
      parameter != info_.hardware_parameters.end()) {
    can_interface_ = parameter->second;
  }
  if (can_interface_.empty() ||
      !read_number(info_, "watchdog_timeout_ms", config.watchdog_timeout_ms) ||
      !read_number(info_, "heartbeat_period_ms", config.heartbeat_period_ms) ||
      !read_number(info_, "heartbeat_timeout_ms", config.heartbeat_timeout_ms) ||
      !read_number(info_, "max_consecutive_crc_errors", config.max_consecutive_crc_errors) ||
      !read_number(info_, "max_seq_stall_frames", config.max_seq_stall_frames) ||
      !read_number(info_, "recovery_valid_frames", config.recovery_valid_frames) ||
      !read_number(info_, "recovery_ramp_rate_rad_s2", config.recovery_ramp_rate_rad_s2) ||
      !read_number(info_, "max_vel_rad_s", config.max_vel_rad_s) ||
      !std::isfinite(config.max_vel_rad_s) || config.max_vel_rad_s <= 0.0) {
    RCLCPP_ERROR(rclcpp::get_logger(kLoggerName),
                 "Invalid CAN interface, timing, recovery threshold or velocity limit");
    return CallbackReturn::ERROR;
  }

  core_ = CanHwCore(config);
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RoboStackCanHardware::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> interfaces;
  if (info_.joints.size() == hw_positions_.size()) {
    interfaces.reserve(2 * hw_positions_.size());
    for (std::size_t i = 0; i < hw_positions_.size(); ++i) {
      interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION,
                              &hw_positions_[i]);
      interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
                              &hw_velocities_[i]);
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface>
RoboStackCanHardware::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> interfaces;
  if (info_.joints.size() == hw_commands_.size()) {
    interfaces.reserve(hw_commands_.size());
    for (std::size_t i = 0; i < hw_commands_.size(); ++i) {
      interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
                              &hw_commands_[i]);
    }
  }
  return interfaces;
}

void RoboStackCanHardware::Unmap::operator()(unsigned char* page) const noexcept {
  munmap(page, 1);
}

CallbackReturn RoboStackCanHardware::on_configure(const rclcpp_lifecycle::State&) {
  if (!socket_.open(can_interface_)) {
    const int error = errno;
    RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Cannot open CAN interface %s: %s",
                 can_interface_.c_str(), std::strerror(error));
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn RoboStackCanHardware::on_activate(const rclcpp_lifecycle::State&) {
  hw_commands_.fill(0.0);
  std::uint64_t now_ms;
  if (!monotonic_ms(now_ms)) {
    RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Cannot read the monotonic clock on activation");
    return CallbackReturn::ERROR;
  }

  if (send_rpdo(socket_, core_.activate(now_ms)) != IoStatus::kOk) {
    core_.deactivate();
    RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Could not send the activation Disable frame");
    return CallbackReturn::ERROR;
  }
  const char* usage_path = std::getenv("ROBOSTACK_HW_RUSAGE_PATH");
  usage_path_ = usage_path ? usage_path : "";
  if (!usage_path_.empty()) {
    usage_ = {};
    warmup_ = 500;
    // A pre-faulted byte lets the benchmark request the final snapshot on the FIFO thread.
    if (const char* marker = std::getenv("ROBOSTACK_HW_FINISH_FLAG")) {
      FILE* f = std::fopen(marker, "rb");
      if (!f) {
        core_.deactivate();
        return CallbackReturn::ERROR;
      }
      void* page = std::fgetc(f) == EOF
                       ? MAP_FAILED
                       : mmap(nullptr, 1, PROT_READ, MAP_SHARED | MAP_POPULATE, fileno(f), 0);
      std::fclose(f);
      if (page == MAP_FAILED) {
        core_.deactivate();
        return CallbackReturn::ERROR;
      }
      finish_flag_.reset(static_cast<unsigned char*>(page));
    }
  }
  const char* path = std::getenv("ROBOSTACK_TX_TRACE_PATH");
  if (path && *path) {
    tx_logger_ = TxTraceLogger::open(path);
    if (!tx_logger_)
      RCLCPP_WARN(rclcpp::get_logger(kLoggerName), "Cannot start RoboTrace writer");
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn RoboStackCanHardware::on_deactivate(const rclcpp_lifecycle::State&) {
  hw_commands_.fill(0.0);
  const auto result = send_rpdo(socket_, core_.deactivate());
  if (!usage_path_.empty()) {
    usage_.finish();
    if (!usage_.save(usage_path_.c_str()))
      RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Incomplete control-thread rusage report");
    finish_flag_.reset();
  }
  tx_logger_.reset();
  if (result != IoStatus::kOk) {
    RCLCPP_ERROR(rclcpp::get_logger(kLoggerName), "Could not send the deactivation Disable frame");
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn RoboStackCanHardware::on_cleanup(const rclcpp_lifecycle::State&) {
  tx_logger_.reset();
  socket_.close();
  return CallbackReturn::SUCCESS;
}

return_type RoboStackCanHardware::read(const rclcpp::Time&, const rclcpp::Duration&) noexcept {
  RtGuardScope rt_guard;
  std::uint64_t now_ms;
  if (!monotonic_ms(now_ms)) {
    return return_type::ERROR;
  }

  canfd_frame frame{};
  IoStatus result = IoStatus::kOk;
  for (std::size_t i = 0; i < kMaxRxPerCycle; ++i) {
    result = socket_.read_frame(frame);
    if (result == IoStatus::kLinkDown) {
      core_.on_link_down(now_ms);
    }
    if (result != IoStatus::kOk) {
      break;
    }
    // The kernel mask only matches low ID bits, so reject any CAN ID flags here.
    if (frame.can_id <= CAN_SFF_MASK && (frame.flags & CANFD_FDF) != 0) {
      core_.on_can_frame(static_cast<std::uint16_t>(frame.can_id), frame.data, frame.len, now_ms);
    }
  }

  const auto feedback = core_.feedback();
  hw_positions_ = {feedback.left_pos, feedback.right_pos};
  hw_velocities_ = {feedback.left_vel, feedback.right_vel};
  return result == IoStatus::kError ? return_type::ERROR : return_type::OK;
}

return_type RoboStackCanHardware::write(const rclcpp::Time&, const rclcpp::Duration&) noexcept {
  RtGuardScope rt_guard;
  if (warmup_ && --warmup_ == 0)
    usage_.start();
  else if (finish_flag_ && __atomic_load_n(finish_flag_.get(), __ATOMIC_ACQUIRE))
    usage_.finish();
  std::uint64_t now_ms;
  if (!monotonic_ms(now_ms)) {
    return return_type::ERROR;
  }
  const auto tx = core_.prepare_tx(hw_commands_[0], hw_commands_[1], now_ms);
  IoStatus command_result;
  if (tx_logger_) {
    const auto before = monotonic_ns();
    command_result = send_rpdo(socket_, tx.command);
    const auto after = monotonic_ns();
    tx_logger_->record({tx.command.seq, before, after,
                        static_cast<std::uint8_t>(command_result == IoStatus::kOk)});
  } else {
    command_result = send_rpdo(socket_, tx.command);
  }
  if (command_result == IoStatus::kLinkDown) {
    core_.on_link_down(now_ms);
    return return_type::OK;
  }
  if (command_result == IoStatus::kError) {
    return return_type::ERROR;
  }
  if (command_result == IoStatus::kOk && tx.command.ctrl_word == protocol::CtrlWord::kDisable) {
    core_.on_recovery_disable_sent();
  }
  if (tx.emit_heartbeat) {
    const auto heartbeat_result =
        send(socket_, protocol::kHeartbeatCanId, tx.heartbeat, protocol::encode_heartbeat);
    if (heartbeat_result == IoStatus::kLinkDown) {
      core_.on_link_down(now_ms);
    } else if (heartbeat_result == IoStatus::kError) {
      return return_type::ERROR;
    }
  }
  return return_type::OK;
}

}  // namespace robostack::hw_can

PLUGINLIB_EXPORT_CLASS(robostack::hw_can::RoboStackCanHardware, hardware_interface::SystemInterface)
