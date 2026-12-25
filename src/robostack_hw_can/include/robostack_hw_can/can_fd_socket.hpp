#ifndef ROBOSTACK_HW_CAN_CAN_FD_SOCKET_HPP_
#define ROBOSTACK_HW_CAN_CAN_FD_SOCKET_HPP_

#include <linux/can.h>

#include <array>
#include <cstdint>
#include <string>

#include "robostack_protocol/protocol_defs.hpp"

namespace robostack::hw_can {

/** @brief Outcome of non-blocking frame transfer. */
enum class IoStatus : std::uint8_t { kOk, kWouldBlock, kError, kLinkDown };

/** @brief Move-only owner of the driver's non-blocking raw CAN socket. */
class CanFdSocket {
 public:
  /** @brief Construct a closed socket. */
  CanFdSocket() noexcept = default;
  /** @brief Release the owned descriptor. */
  ~CanFdSocket() noexcept;

  CanFdSocket(const CanFdSocket&) = delete;
  CanFdSocket& operator=(const CanFdSocket&) = delete;
  /** @brief Take ownership of another socket's descriptor. */
  CanFdSocket(CanFdSocket&& other) noexcept;
  /** @brief Close the current descriptor and take ownership from another socket. */
  CanFdSocket& operator=(CanFdSocket&& other) noexcept;

  /**
   * @brief Bind a new socket and replace the current one after successful configuration.
   * @param ifname Name of a Linux CAN interface.
   * @return True on success. Failure sets errno.
   */
  bool open(const std::string& ifname) noexcept;

  /** @brief Release the descriptor while preserving errno. */
  void close() noexcept;

  /**
   * @brief Read one frame without blocking.
   * @param out_frame Destination, changed only on success. CANFD_FDF identifies FD frames.
   * @return Result of the read.
   */
  IoStatus read_frame(canfd_frame& out_frame) noexcept;

  /**
   * @brief Send one standard CAN FD frame without blocking.
   * @param can_id Standard CAN identifier.
   * @param payload Source buffer.
   * @param len Legal CAN FD payload length.
   * @return Result of the write.
   */
  IoStatus write_frame(std::uint16_t can_id,
                       const std::array<std::uint8_t, protocol::kMaxFrameLength>& payload,
                       std::uint8_t len) noexcept;

 private:
  friend class GuardTransportTest;
  int fd_ = -1;
};

}  // namespace robostack::hw_can

#endif  // ROBOSTACK_HW_CAN_CAN_FD_SOCKET_HPP_
