#ifndef ROBOSTACK_PROTOCOL_PROTOCOL_DEFS_HPP_
#define ROBOSTACK_PROTOCOL_PROTOCOL_DEFS_HPP_

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace robostack::protocol {

inline constexpr std::size_t kMaxFrameLength = 64;

inline constexpr std::uint16_t kRpdoCmdCanId = 0x101;
inline constexpr std::uint16_t kTpdoFbCanId = 0x201;
inline constexpr std::uint16_t kHeartbeatCanId = 0x701;
inline constexpr std::uint16_t kEmcyCanId = 0x081;

inline constexpr std::uint8_t kRpdoCmdPayloadLength = 20;
inline constexpr std::uint8_t kTpdoFbPayloadLength = 28;
inline constexpr std::uint8_t kHeartbeatPayloadLength = 5;
inline constexpr std::uint8_t kEmcyPayloadLength = 3;

inline constexpr std::uint8_t kRpdoCmdFrameLength = kRpdoCmdPayloadLength;
inline constexpr std::uint8_t kTpdoFbFrameLength = 32;
inline constexpr std::uint8_t kHeartbeatFrameLength = kHeartbeatPayloadLength;
inline constexpr std::uint8_t kEmcyFrameLength = kEmcyPayloadLength;

/** @brief Control command carried by RPDO_CMD. */
enum class CtrlWord : std::uint8_t { kDisable = 0, kEnable = 1, kEStop = 2 };

/** @brief Drive status carried by TPDO_FB. */
enum class StatusWord : std::uint8_t { kReady = 0, kRunning = 1, kFault = 2 };

/** @brief Node lifecycle state carried by HEARTBEAT. */
enum class NodeState : std::uint8_t {
  kBootup = 0,
  kPreOperational = 1,
  kOperational = 2,
  kStopped = 3
};

/** @brief Error code carried by EMCY. */
enum class ErrorCode : std::uint16_t {
  kNone = 0x0000,
  kWatchdogTimeout = 0x1001,
  kCrcError = 0x1002,
  kBusOff = 0x2001,
};

/** @brief Command sequence, wheel velocity setpoints in rad/s, and control word. */
struct RpdoCmd {
  std::uint32_t seq;
  float left_vel_cmd;
  float right_vel_cmd;
  CtrlWord ctrl_word;
};

/** @brief Feedback sequence, wheel positions in rad, velocities in rad/s, and drive status. */
struct TpdoFb {
  std::uint32_t seq;
  float left_pos;
  float right_pos;
  float left_vel;
  float right_vel;
  StatusWord status_word;
};

/** @brief Node state and uptime in milliseconds. */
struct Heartbeat {
  NodeState node_state;
  std::uint32_t uptime_ms;
};

/** @brief Emergency error code and error register. */
struct Emcy {
  ErrorCode error_code;
  std::uint8_t error_reg;
};

static_assert(std::is_pod_v<RpdoCmd> && sizeof(RpdoCmd) <= kMaxFrameLength);
static_assert(std::is_pod_v<TpdoFb> && sizeof(TpdoFb) <= kMaxFrameLength);
static_assert(std::is_pod_v<Heartbeat> && sizeof(Heartbeat) <= kMaxFrameLength);
static_assert(std::is_pod_v<Emcy> && sizeof(Emcy) <= kMaxFrameLength);

}  // namespace robostack::protocol

#endif  // ROBOSTACK_PROTOCOL_PROTOCOL_DEFS_HPP_
