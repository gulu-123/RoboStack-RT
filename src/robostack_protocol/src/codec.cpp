#include "robostack_protocol/codec.hpp"

#include <cmath>
#include <cstring>
#include <limits>

#include "robostack_protocol/crc32.hpp"

namespace robostack::protocol {
namespace {

constexpr std::size_t kRpdoCrcOffset = 16;
constexpr std::size_t kTpdoCrcOffset = 24;

static_assert(sizeof(float) == sizeof(std::uint32_t) && std::numeric_limits<float>::is_iec559,
              "The protocol requires IEEE 754 binary32 floats");

void write_u16(std::uint8_t* dst, std::uint16_t value) noexcept {
  dst[0] = static_cast<std::uint8_t>(value);
  dst[1] = static_cast<std::uint8_t>(value >> 8U);
}

std::uint16_t read_u16(const std::uint8_t* src) noexcept {
  return static_cast<std::uint16_t>(src[0] | (static_cast<std::uint16_t>(src[1]) << 8U));
}

void write_u32(std::uint8_t* dst, std::uint32_t value) noexcept {
  for (std::size_t i = 0; i < sizeof(value); ++i) {
    dst[i] = static_cast<std::uint8_t>(value >> (8U * i));
  }
}

std::uint32_t read_u32(const std::uint8_t* src) noexcept {
  std::uint32_t value = 0;
  for (std::size_t i = 0; i < sizeof(value); ++i) {
    value |= static_cast<std::uint32_t>(src[i]) << (8U * i);
  }
  return value;
}

void write_float(std::uint8_t* dst, float value) noexcept {
  std::uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  write_u32(dst, bits);
}

float read_float(const std::uint8_t* src) noexcept {
  const auto bits = read_u32(src);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

bool valid(const RpdoCmd& msg) noexcept {
  return msg.ctrl_word <= CtrlWord::kEStop && std::isfinite(msg.left_vel_cmd) &&
         std::isfinite(msg.right_vel_cmd);
}

bool valid(const TpdoFb& msg) noexcept {
  return msg.status_word <= StatusWord::kFault && std::isfinite(msg.left_pos) &&
         std::isfinite(msg.right_pos) && std::isfinite(msg.left_vel) &&
         std::isfinite(msg.right_vel);
}

bool valid(ErrorCode code) noexcept {
  switch (code) {
    case ErrorCode::kNone:
    case ErrorCode::kWatchdogTimeout:
    case ErrorCode::kCrcError:
    case ErrorCode::kBusOff:
      return true;
  }
  return false;
}

DecodeStatus check_pdo(const std::uint8_t* data, std::uint8_t len, std::uint8_t expected_len,
                       std::size_t crc_offset) noexcept {
  if (data == nullptr || len != expected_len) {
    return DecodeStatus::kInvalidLength;
  }
  if (compute_crc32(data, crc_offset) != read_u32(data + crc_offset)) {
    return DecodeStatus::kCrcMismatch;
  }
  return DecodeStatus::kOk;
}

}  // namespace

std::uint8_t encode_rpdo_cmd(const RpdoCmd& msg,
                             std::array<std::uint8_t, kMaxFrameLength>& out_buf) noexcept {
  if (!valid(msg)) {
    return 0;
  }
  out_buf.fill(0);
  auto* data = out_buf.data();
  write_u32(data, msg.seq);
  write_float(data + 4, msg.left_vel_cmd);
  write_float(data + 8, msg.right_vel_cmd);
  data[12] = static_cast<std::uint8_t>(msg.ctrl_word);
  write_u32(data + kRpdoCrcOffset, compute_crc32(data, kRpdoCrcOffset));
  return kRpdoCmdFrameLength;
}

DecodeStatus decode_rpdo_cmd(const std::uint8_t* data, std::uint8_t len,
                             RpdoCmd& out_msg) noexcept {
  const auto status = check_pdo(data, len, kRpdoCmdFrameLength, kRpdoCrcOffset);
  if (status != DecodeStatus::kOk) {
    return status;
  }
  const RpdoCmd msg{read_u32(data), read_float(data + 4), read_float(data + 8),
                    static_cast<CtrlWord>(data[12])};
  if (!valid(msg)) {
    return DecodeStatus::kInvalidField;
  }
  out_msg = msg;
  return DecodeStatus::kOk;
}

std::uint8_t encode_tpdo_fb(const TpdoFb& msg,
                            std::array<std::uint8_t, kMaxFrameLength>& out_buf) noexcept {
  if (!valid(msg)) {
    return 0;
  }
  out_buf.fill(0);
  auto* data = out_buf.data();
  write_u32(data, msg.seq);
  write_float(data + 4, msg.left_pos);
  write_float(data + 8, msg.right_pos);
  write_float(data + 12, msg.left_vel);
  write_float(data + 16, msg.right_vel);
  data[20] = static_cast<std::uint8_t>(msg.status_word);
  write_u32(data + kTpdoCrcOffset, compute_crc32(data, kTpdoCrcOffset));
  return kTpdoFbFrameLength;
}

DecodeStatus decode_tpdo_fb(const std::uint8_t* data, std::uint8_t len, TpdoFb& out_msg) noexcept {
  const auto status = check_pdo(data, len, kTpdoFbFrameLength, kTpdoCrcOffset);
  if (status != DecodeStatus::kOk) {
    return status;
  }
  const TpdoFb msg{read_u32(data),        read_float(data + 4),  read_float(data + 8),
                   read_float(data + 12), read_float(data + 16), static_cast<StatusWord>(data[20])};
  if (!valid(msg)) {
    return DecodeStatus::kInvalidField;
  }
  out_msg = msg;
  return DecodeStatus::kOk;
}

std::uint8_t encode_heartbeat(const Heartbeat& msg,
                              std::array<std::uint8_t, kMaxFrameLength>& out_buf) noexcept {
  if (msg.node_state > NodeState::kStopped) {
    return 0;
  }
  out_buf.fill(0);
  out_buf[0] = static_cast<std::uint8_t>(msg.node_state);
  write_u32(out_buf.data() + 1, msg.uptime_ms);
  return kHeartbeatFrameLength;
}

DecodeStatus decode_heartbeat(const std::uint8_t* data, std::uint8_t len,
                              Heartbeat& out_msg) noexcept {
  if (data == nullptr || len != kHeartbeatFrameLength) {
    return DecodeStatus::kInvalidLength;
  }
  const auto state = static_cast<NodeState>(data[0]);
  if (state > NodeState::kStopped) {
    return DecodeStatus::kInvalidField;
  }
  out_msg = {state, read_u32(data + 1)};
  return DecodeStatus::kOk;
}

std::uint8_t encode_emcy(const Emcy& msg,
                         std::array<std::uint8_t, kMaxFrameLength>& out_buf) noexcept {
  if (!valid(msg.error_code)) {
    return 0;
  }
  out_buf.fill(0);
  write_u16(out_buf.data(), static_cast<std::uint16_t>(msg.error_code));
  out_buf[2] = msg.error_reg;
  return kEmcyFrameLength;
}

DecodeStatus decode_emcy(const std::uint8_t* data, std::uint8_t len, Emcy& out_msg) noexcept {
  if (data == nullptr || len != kEmcyFrameLength) {
    return DecodeStatus::kInvalidLength;
  }
  const auto code = static_cast<ErrorCode>(read_u16(data));
  if (!valid(code)) {
    return DecodeStatus::kInvalidField;
  }
  out_msg = {code, data[2]};
  return DecodeStatus::kOk;
}

}  // namespace robostack::protocol
