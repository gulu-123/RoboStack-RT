#ifndef ROBOSTACK_PROTOCOL_CRC32_HPP_
#define ROBOSTACK_PROTOCOL_CRC32_HPP_

#include <cstddef>
#include <cstdint>

namespace robostack::protocol {

/**
 * @brief Compute reflected IEEE 802.3 CRC32.
 * @param data Readable input bytes, or nullptr for empty input.
 * @param len Number of input bytes.
 * @return The CRC32. Empty input and nullptr return zero.
 */
std::uint32_t compute_crc32(const std::uint8_t* data, std::size_t len) noexcept;

}  // namespace robostack::protocol

#endif  // ROBOSTACK_PROTOCOL_CRC32_HPP_
