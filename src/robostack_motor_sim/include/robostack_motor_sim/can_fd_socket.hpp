#ifndef ROBOSTACK_MOTOR_SIM_CAN_FD_SOCKET_HPP_
#define ROBOSTACK_MOTOR_SIM_CAN_FD_SOCKET_HPP_

#include <linux/can.h>

#include <array>
#include <cstdint>
#include <string>

#include "robostack_protocol/protocol_defs.hpp"

namespace robostack::motor_sim {

/** @brief Outcome of a non-blocking SocketCAN read or write. */
enum class IoStatus : std::uint8_t { kOk, kWouldBlock, kError };

/** @brief Move-only owner of a non-blocking SocketCAN FD socket. */
class CanFdSocket {
 public:
  /** @brief Construct an unopened socket. */
  CanFdSocket() noexcept = default;
  /** @brief Close the owned descriptor. */
  ~CanFdSocket() noexcept;

  CanFdSocket(const CanFdSocket&) = delete;
  CanFdSocket& operator=(const CanFdSocket&) = delete;
  /** @brief Transfer the descriptor from another socket. */
  CanFdSocket(CanFdSocket&& other) noexcept;
  /** @brief Close the current descriptor and take ownership from another socket. */
  CanFdSocket& operator=(CanFdSocket&& other) noexcept;

  /**
   * @brief Configure and bind a socket for RPDO reception. Call during initialization.
   * @param ifname Linux CAN interface name.
   * @return True on success. Failure sets errno and preserves the current descriptor.
   */
  bool open(const std::string& ifname) noexcept;

  /**
   * @brief Read one CAN or CAN FD data structure without blocking.
   * @param out_frame Destination frame, updated only on success.
   * @return Read result. Classical CAN is returned with its flags cleared.
   */
  IoStatus read_frame(canfd_frame& out_frame) noexcept;

  /**
   * @brief Send a standard CAN FD data frame without blocking.
   * @param can_id Standard identifier without flags.
   * @param payload Source bytes.
   * @param len Legal CAN FD payload length.
   * @return Write result, including kWouldBlock for a temporarily full queue.
   */
  IoStatus write_frame(std::uint16_t can_id,
                       const std::array<std::uint8_t, protocol::kMaxFrameLength>& payload,
                       std::uint8_t len) noexcept;

 private:
  void close() noexcept;

  int fd_ = -1;
};

}  // namespace robostack::motor_sim

#endif  // ROBOSTACK_MOTOR_SIM_CAN_FD_SOCKET_HPP_
