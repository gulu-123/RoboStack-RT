#ifndef ROBOSTACK_PROTOCOL_CODEC_HPP_
#define ROBOSTACK_PROTOCOL_CODEC_HPP_

#include <array>
#include <cstdint>

#include "robostack_protocol/protocol_defs.hpp"

namespace robostack::protocol {

/** @brief Outcome of decoding a complete CAN FD payload. */
enum class DecodeStatus : std::uint8_t {
  kOk = 0,
  kInvalidLength,  ///< Null data or an incorrect wire length.
  kCrcMismatch,    ///< The CRC differs from the protected bytes.
  kInvalidField,   ///< An enum value is unknown or a float is non-finite.
};

/**
 * @brief Encode an RPDO_CMD into a zero-filled CAN FD buffer.
 * @param msg Velocity command to encode.
 * @param out_buf Destination buffer. Unchanged on failure.
 * @return The wire length, or zero if a field is invalid.
 */
std::uint8_t encode_rpdo_cmd(const RpdoCmd& msg,
                             std::array<std::uint8_t, kMaxFrameLength>& out_buf) noexcept;

/**
 * @brief Decode an RPDO_CMD.
 * @param data Readable payload bytes.
 * @param len Actual wire length.
 * @param out_msg Decoded command. Unchanged on failure.
 * @return The first validation failure, or kOk.
 */
DecodeStatus decode_rpdo_cmd(const std::uint8_t* data, std::uint8_t len, RpdoCmd& out_msg) noexcept;

/**
 * @brief Encode a TPDO_FB with zero CAN FD padding.
 * @param msg Drive feedback to encode.
 * @param out_buf Destination buffer. Unchanged on failure.
 * @return The wire length, or zero if a field is invalid.
 */
std::uint8_t encode_tpdo_fb(const TpdoFb& msg,
                            std::array<std::uint8_t, kMaxFrameLength>& out_buf) noexcept;

/**
 * @brief Decode a TPDO_FB.
 * @param data Readable payload bytes.
 * @param len Actual wire length including CAN FD padding.
 * @param out_msg Decoded feedback. Unchanged on failure.
 * @return The first validation failure, or kOk.
 */
DecodeStatus decode_tpdo_fb(const std::uint8_t* data, std::uint8_t len, TpdoFb& out_msg) noexcept;

/**
 * @brief Encode a HEARTBEAT.
 * @param msg Heartbeat to encode.
 * @param out_buf Destination buffer. Unchanged on failure.
 * @return The wire length, or zero if the node state is invalid.
 */
std::uint8_t encode_heartbeat(const Heartbeat& msg,
                              std::array<std::uint8_t, kMaxFrameLength>& out_buf) noexcept;

/**
 * @brief Decode a HEARTBEAT.
 * @param data Readable payload bytes.
 * @param len Actual wire length.
 * @param out_msg Decoded heartbeat. Unchanged on failure.
 * @return The first validation failure, or kOk.
 */
DecodeStatus decode_heartbeat(const std::uint8_t* data, std::uint8_t len,
                              Heartbeat& out_msg) noexcept;

/**
 * @brief Encode an EMCY.
 * @param msg Emergency message to encode.
 * @param out_buf Destination buffer. Unchanged on failure.
 * @return The wire length, or zero if the error code is invalid.
 */
std::uint8_t encode_emcy(const Emcy& msg,
                         std::array<std::uint8_t, kMaxFrameLength>& out_buf) noexcept;

/**
 * @brief Decode an EMCY.
 * @param data Readable payload bytes.
 * @param len Actual wire length.
 * @param out_msg Decoded emergency message. Unchanged on failure.
 * @return The first validation failure, or kOk.
 */
DecodeStatus decode_emcy(const std::uint8_t* data, std::uint8_t len, Emcy& out_msg) noexcept;

}  // namespace robostack::protocol

#endif  // ROBOSTACK_PROTOCOL_CODEC_HPP_
