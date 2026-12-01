#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <tuple>
#include <type_traits>

#include "robostack_protocol/codec.hpp"
#include "robostack_protocol/crc32.hpp"

namespace robostack::protocol {
namespace {

using Buffer = std::array<std::uint8_t, kMaxFrameLength>;

constexpr RpdoCmd kCommand{0x12345678, 1.5F, -2.5F, CtrlWord::kEnable};
constexpr TpdoFb kFeedback{0xFEDCBA98, -1.25F, 2.5F, 0.0F, -4.0F, StatusWord::kFault};
constexpr Heartbeat kHeartbeat{NodeState::kStopped, 0x89ABCDEF};
constexpr Emcy kEmcy{ErrorCode::kBusOff, 0xA5};
constexpr RpdoCmd kSavedCommand{23, -9.0F, 17.0F, CtrlWord::kEStop};
constexpr TpdoFb kSavedFeedback{31, 7.0F, -8.0F, 9.0F, 10.0F, StatusWord::kRunning};
constexpr Heartbeat kSavedHeartbeat{NodeState::kBootup, 42};
constexpr Emcy kSavedEmcy{ErrorCode::kCrcError, 0x5A};

constexpr std::array<std::uint8_t, 20> kCommandWire{0x78, 0x56, 0x34, 0x12, 0x00, 0x00, 0xC0,
                                                    0x3F, 0x00, 0x00, 0x20, 0xC0, 0x01, 0x00,
                                                    0x00, 0x00, 0xD7, 0x04, 0xBE, 0x55};
constexpr std::array<std::uint8_t, 32> kFeedbackWire{
    0x98, 0xBA, 0xDC, 0xFE, 0x00, 0x00, 0xA0, 0xBF, 0x00, 0x00, 0x20, 0x40, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x80, 0xC0, 0x02, 0x00, 0x00, 0x00, 0xDD, 0xF2, 0xA1, 0x3D, 0x00, 0x00, 0x00, 0x00};
constexpr std::array<std::uint8_t, 5> kHeartbeatWire{0x03, 0xEF, 0xCD, 0xAB, 0x89};
constexpr std::array<std::uint8_t, 3> kEmcyWire{0x01, 0x20, 0xA5};

auto fields(const RpdoCmd& msg) {
  return std::tie(msg.seq, msg.left_vel_cmd, msg.right_vel_cmd, msg.ctrl_word);
}

auto fields(const TpdoFb& msg) {
  return std::tie(msg.seq, msg.left_pos, msg.right_pos, msg.left_vel, msg.right_vel,
                  msg.status_word);
}

auto fields(const Heartbeat& msg) {
  return std::tie(msg.node_state, msg.uptime_ms);
}
auto fields(const Emcy& msg) {
  return std::tie(msg.error_code, msg.error_reg);
}

template <typename T>
using Encoder = std::uint8_t (*)(const T&, Buffer&) noexcept;

template <typename T>
using Decoder = DecodeStatus (*)(const std::uint8_t*, std::uint8_t, T&) noexcept;

template <typename T, std::size_t N>
void expect_round_trip(Encoder<T> encode, Decoder<T> decode, const T& msg,
                       const std::array<std::uint8_t, N>& golden) {
  Buffer buffer;
  buffer.fill(0xFF);
  const auto len = encode(msg, buffer);
  ASSERT_EQ(len, N);
  EXPECT_TRUE(std::equal(golden.begin(), golden.end(), buffer.begin()));
  EXPECT_TRUE(std::all_of(buffer.begin() + N, buffer.end(), [](auto byte) { return byte == 0; }));

  T decoded{};
  ASSERT_EQ(decode(buffer.data(), len, decoded), DecodeStatus::kOk);
  EXPECT_EQ(fields(decoded), fields(msg));
  decoded = {};
  ASSERT_EQ(decode(golden.data(), N, decoded), DecodeStatus::kOk);
  EXPECT_EQ(fields(decoded), fields(msg));
}

template <typename T>
void expect_decode_failure(Decoder<T> decode, const std::uint8_t* data, std::uint8_t len,
                           DecodeStatus expected, const T& sentinel) {
  T output = sentinel;
  EXPECT_EQ(decode(data, len, output), expected);
  EXPECT_EQ(fields(output), fields(sentinel));
}

template <typename T>
void expect_encode_failure(Encoder<T> encode, const T& msg) {
  Buffer sentinel;
  sentinel.fill(0xA5);
  auto output = sentinel;
  EXPECT_EQ(encode(msg, output), 0);
  EXPECT_EQ(output, sentinel);
}

template <typename T, std::size_t N>
void expect_bit_flips_rejected(Decoder<T> decode, const std::array<std::uint8_t, N>& golden,
                               std::size_t protected_length, const T& sentinel) {
  for (std::size_t byte = 0; byte < protected_length; ++byte) {
    for (unsigned bit = 0; bit < 8; ++bit) {
      SCOPED_TRACE(byte * 8 + bit);
      auto wire = golden;
      wire[byte] ^= static_cast<std::uint8_t>(1U << bit);
      expect_decode_failure(decode, wire.data(), N, DecodeStatus::kCrcMismatch, sentinel);
    }
  }
}

template <typename T>
void expect_bad_lengths(Decoder<T> decode, std::uint8_t exact_len, const T& sentinel) {
  const Buffer buffer{};
  expect_decode_failure(decode, nullptr, exact_len, DecodeStatus::kInvalidLength, sentinel);
  for (unsigned len = 0; len <= 255; ++len) {
    if (len != exact_len) {
      SCOPED_TRACE(len);
      expect_decode_failure(decode, buffer.data(), static_cast<std::uint8_t>(len),
                            DecodeStatus::kInvalidLength, sentinel);
    }
  }
}

void put_u32(std::uint8_t* data, std::uint32_t value) {
  for (unsigned byte = 0; byte < 4; ++byte) {
    data[byte] = static_cast<std::uint8_t>(value >> (8U * byte));
  }
}

void update_crc(std::uint8_t* data, std::size_t crc_offset) {
  put_u32(data + crc_offset, compute_crc32(data, crc_offset));
}

TEST(Crc32, StandardAndEmptyInputs) {
  constexpr std::array<std::uint8_t, 9> input{'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(compute_crc32(input.data(), input.size()), 0xCBF43926U);
  EXPECT_EQ(compute_crc32(input.data(), 0), 0U);
  EXPECT_EQ(compute_crc32(nullptr, 0), 0U);
  EXPECT_EQ(compute_crc32(nullptr, input.size()), 0U);
}

TEST(Codec, RpdoRoundTripAndGoldenVector) {
  expect_round_trip(encode_rpdo_cmd, decode_rpdo_cmd, kCommand, kCommandWire);
}

TEST(Codec, TpdoRoundTripAndGoldenVector) {
  expect_round_trip(encode_tpdo_fb, decode_tpdo_fb, kFeedback, kFeedbackWire);
}

TEST(Codec, HeartbeatRoundTripAndGoldenVector) {
  expect_round_trip(encode_heartbeat, decode_heartbeat, kHeartbeat, kHeartbeatWire);
}

TEST(Codec, EmcyRoundTripAndGoldenVector) {
  expect_round_trip(encode_emcy, decode_emcy, kEmcy, kEmcyWire);
}

TEST(Codec, AdditionalValidEnumValues) {
  Buffer wire{};
  for (const auto control : {CtrlWord::kDisable, CtrlWord::kEStop}) {
    const RpdoCmd command{0, 0.0F, 0.0F, control};
    RpdoCmd decoded{};
    ASSERT_EQ(encode_rpdo_cmd(command, wire), kRpdoCmdFrameLength);
    ASSERT_EQ(decode_rpdo_cmd(wire.data(), kRpdoCmdFrameLength, decoded), DecodeStatus::kOk);
    EXPECT_EQ(fields(decoded), fields(command));
  }
  for (const auto status : {StatusWord::kReady, StatusWord::kRunning}) {
    auto feedback = kFeedback;
    feedback.status_word = status;
    TpdoFb decoded{};
    ASSERT_EQ(encode_tpdo_fb(feedback, wire), kTpdoFbFrameLength);
    ASSERT_EQ(decode_tpdo_fb(wire.data(), kTpdoFbFrameLength, decoded), DecodeStatus::kOk);
    EXPECT_EQ(decoded.status_word, status);
  }
  for (const auto state :
       {NodeState::kBootup, NodeState::kPreOperational, NodeState::kOperational}) {
    const Heartbeat heartbeat{state, 0xFFFFFFFFU};
    Heartbeat decoded{};
    ASSERT_EQ(encode_heartbeat(heartbeat, wire), kHeartbeatFrameLength);
    ASSERT_EQ(decode_heartbeat(wire.data(), kHeartbeatFrameLength, decoded), DecodeStatus::kOk);
    EXPECT_EQ(fields(decoded), fields(heartbeat));
  }
  for (const auto code : {ErrorCode::kNone, ErrorCode::kWatchdogTimeout, ErrorCode::kCrcError}) {
    const Emcy emcy{code, 0};
    Emcy decoded{};
    ASSERT_EQ(encode_emcy(emcy, wire), kEmcyFrameLength);
    ASSERT_EQ(decode_emcy(wire.data(), kEmcyFrameLength, decoded), DecodeStatus::kOk);
    EXPECT_EQ(fields(decoded), fields(emcy));
  }
}

TEST(Codec, RejectsEverySingleBitFlipInPdoPayloadAndCrc) {
  expect_bit_flips_rejected(decode_rpdo_cmd, kCommandWire, kRpdoCmdPayloadLength, kSavedCommand);
  expect_bit_flips_rejected(decode_tpdo_fb, kFeedbackWire, kTpdoFbPayloadLength, kSavedFeedback);
}

TEST(Codec, IgnoresReservedBytesAndPadding) {
  auto command = kCommandWire;
  std::fill(command.begin() + 13, command.begin() + 16, 0xFF);
  update_crc(command.data(), 16);
  RpdoCmd decoded_command{};
  ASSERT_EQ(decode_rpdo_cmd(command.data(), command.size(), decoded_command), DecodeStatus::kOk);
  EXPECT_EQ(fields(decoded_command), fields(kCommand));

  auto feedback = kFeedbackWire;
  std::fill(feedback.begin() + 21, feedback.begin() + 24, 0xFF);
  update_crc(feedback.data(), 24);
  std::fill(feedback.begin() + 28, feedback.end(), 0xFF);
  TpdoFb decoded_feedback{};
  ASSERT_EQ(decode_tpdo_fb(feedback.data(), feedback.size(), decoded_feedback), DecodeStatus::kOk);
  EXPECT_EQ(fields(decoded_feedback), fields(kFeedback));
}

TEST(Codec, RejectsNonFiniteValuesInEveryPdoFloat) {
  constexpr auto kInf = std::numeric_limits<float>::infinity();
  constexpr std::array<float, 3> values{std::numeric_limits<float>::quiet_NaN(), kInf, -kInf};
  constexpr std::array<std::uint32_t, 3> wire_bits{0x7FC00000, 0x7F800000, 0xFF800000};
  constexpr std::array command_fields{&RpdoCmd::left_vel_cmd, &RpdoCmd::right_vel_cmd};
  constexpr std::array feedback_fields{&TpdoFb::left_pos, &TpdoFb::right_pos, &TpdoFb::left_vel,
                                       &TpdoFb::right_vel};

  for (std::size_t value = 0; value < values.size(); ++value) {
    SCOPED_TRACE(value);
    for (std::size_t field = 0; field < command_fields.size(); ++field) {
      auto command = kCommand;
      command.*command_fields[field] = values[value];
      expect_encode_failure(encode_rpdo_cmd, command);
      auto wire = kCommandWire;
      put_u32(wire.data() + 4 * (field + 1), wire_bits[value]);
      update_crc(wire.data(), 16);
      expect_decode_failure(decode_rpdo_cmd, wire.data(), wire.size(), DecodeStatus::kInvalidField,
                            kSavedCommand);
    }
    for (std::size_t field = 0; field < feedback_fields.size(); ++field) {
      auto feedback = kFeedback;
      feedback.*feedback_fields[field] = values[value];
      expect_encode_failure(encode_tpdo_fb, feedback);
      auto wire = kFeedbackWire;
      put_u32(wire.data() + 4 * (field + 1), wire_bits[value]);
      update_crc(wire.data(), 24);
      expect_decode_failure(decode_tpdo_fb, wire.data(), wire.size(), DecodeStatus::kInvalidField,
                            kSavedFeedback);
    }
  }
}

template <typename Enum>
Enum unnamed_enum(std::underlying_type_t<Enum> value) {
  // Fixed-underlying enums may hold unnamed values for rejection tests.
  return static_cast<Enum>(value);  // NOLINT(clang-analyzer-optin.core.EnumCastOutOfRange)
}

TEST(Codec, RejectsUnknownEnums) {
  auto command = kCommand;
  command.ctrl_word = unnamed_enum<CtrlWord>(0xFF);
  expect_encode_failure(encode_rpdo_cmd, command);
  auto command_wire = kCommandWire;
  command_wire[12] = 0xFF;
  update_crc(command_wire.data(), 16);
  expect_decode_failure(decode_rpdo_cmd, command_wire.data(), command_wire.size(),
                        DecodeStatus::kInvalidField, kSavedCommand);

  auto feedback = kFeedback;
  feedback.status_word = unnamed_enum<StatusWord>(0xFF);
  expect_encode_failure(encode_tpdo_fb, feedback);
  auto feedback_wire = kFeedbackWire;
  feedback_wire[20] = 0xFF;
  update_crc(feedback_wire.data(), 24);
  expect_decode_failure(decode_tpdo_fb, feedback_wire.data(), feedback_wire.size(),
                        DecodeStatus::kInvalidField, kSavedFeedback);

  const Heartbeat heartbeat{unnamed_enum<NodeState>(0xFF), 42};
  expect_encode_failure(encode_heartbeat, heartbeat);
  auto heartbeat_wire = kHeartbeatWire;
  heartbeat_wire[0] = 0xFF;
  expect_decode_failure(decode_heartbeat, heartbeat_wire.data(), heartbeat_wire.size(),
                        DecodeStatus::kInvalidField, kSavedHeartbeat);

  const Emcy emcy{unnamed_enum<ErrorCode>(0x1003), 0xFE};
  expect_encode_failure(encode_emcy, emcy);
  auto emcy_wire = kEmcyWire;
  emcy_wire[0] = 0x03;
  emcy_wire[1] = 0x10;
  expect_decode_failure(decode_emcy, emcy_wire.data(), emcy_wire.size(),
                        DecodeStatus::kInvalidField, kSavedEmcy);
}

TEST(Codec, RejectsNullAndEveryIncorrectWireLength) {
  expect_bad_lengths(decode_rpdo_cmd, kRpdoCmdFrameLength, kSavedCommand);
  expect_bad_lengths(decode_tpdo_fb, kTpdoFbFrameLength, kSavedFeedback);
  expect_bad_lengths(decode_heartbeat, kHeartbeatFrameLength, kSavedHeartbeat);
  expect_bad_lengths(decode_emcy, kEmcyFrameLength, kSavedEmcy);
}

}  // namespace
}  // namespace robostack::protocol
