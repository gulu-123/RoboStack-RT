#include "robostack_protocol/crc32.hpp"

#include <array>

namespace robostack::protocol {
namespace {

constexpr std::uint32_t kPolynomial = 0xEDB88320U;
constexpr std::uint32_t kInitialAndFinalXor = 0xFFFFFFFFU;

constexpr std::array<std::uint32_t, 256> make_crc_table() noexcept {
  std::array<std::uint32_t, 256> table{};
  for (std::size_t i = 0; i < table.size(); ++i) {
    auto entry = static_cast<std::uint32_t>(i);
    for (unsigned bit = 0; bit < 8; ++bit) {
      entry = (entry & 1U) != 0U ? (entry >> 1U) ^ kPolynomial : entry >> 1U;
    }
    table[i] = entry;
  }
  return table;
}

constexpr auto kCrcTable = make_crc_table();

}  // namespace

std::uint32_t compute_crc32(const std::uint8_t* data, std::size_t len) noexcept {
  if (data == nullptr) {
    return 0;
  }
  auto crc = kInitialAndFinalXor;
  for (std::size_t i = 0; i < len; ++i) {
    const auto index = static_cast<std::uint8_t>(crc ^ data[i]);
    crc = (crc >> 8U) ^ kCrcTable[index];
  }
  return crc ^ kInitialAndFinalXor;
}

}  // namespace robostack::protocol
