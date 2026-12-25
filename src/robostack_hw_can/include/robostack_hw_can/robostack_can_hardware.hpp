#ifndef ROBOSTACK_HW_CAN_ROBOSTACK_CAN_HARDWARE_HPP_
#define ROBOSTACK_HW_CAN_ROBOSTACK_CAN_HARDWARE_HPP_

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "robostack_hw_can/can_fd_socket.hpp"
#include "robostack_hw_can/can_hw_core.hpp"
#include "robostack_hw_can/tx_trace_logger.hpp"
#include "robostack_rt_guard/rt_rusage_probe.hpp"

namespace robostack::hw_can {

/** @brief Jazzy system interface for the left and right CAN FD wheel joints, in URDF order. */
class RoboStackCanHardware : public hardware_interface::SystemInterface {
 public:
  /** @brief Validate joint interfaces and read hardware parameters from the URDF. */
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;

  /** @brief Export position and velocity pointers for each joint. */
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  /** @brief Export the velocity command pointer for each joint. */
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  /** @brief Bind the configured non-blocking CAN FD socket. */
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&) override;

  /** @brief Send a startup Disable before exposing active motion commands. */
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override;

  /** @brief Clear controller commands and send a shutdown Disable. */
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override;

  /** @brief Release the socket. */
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override;

  /** @brief Process available frames, up to the fixed per-cycle limit. */
  hardware_interface::return_type read(const rclcpp::Time&,
                                       const rclcpp::Duration&) noexcept override;

  /** @brief Send the next cyclic command and any scheduled heartbeat. */
  hardware_interface::return_type write(const rclcpp::Time&,
                                        const rclcpp::Duration&) noexcept override;

 private:
  std::string can_interface_ = "vcan0";
  CanFdSocket socket_;
  std::unique_ptr<TxTraceLogger> tx_logger_;
  CanHwCore core_;
  RtRusageProbe usage_;
  std::string usage_path_;
  unsigned warmup_ = 0;
  struct Unmap {
    void operator()(unsigned char* page) const noexcept;
  };
  std::unique_ptr<unsigned char, Unmap> finish_flag_;
  std::array<double, 2> hw_positions_{};
  std::array<double, 2> hw_velocities_{};
  std::array<double, 2> hw_commands_{};
};

}  // namespace robostack::hw_can

#endif  // ROBOSTACK_HW_CAN_ROBOSTACK_CAN_HARDWARE_HPP_
