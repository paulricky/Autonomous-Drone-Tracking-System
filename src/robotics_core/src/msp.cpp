#include "robotics_core/msp.hpp"

#include <stdexcept>

namespace robotics::msp {
std::optional<ApiVersion> decode_api_version(const Packet& p) {
  if (p.error || p.command != kApiVersion || p.payload.size() != 3)
    return std::nullopt;
  return ApiVersion{p.payload[0], p.payload[1], p.payload[2]};
}
std::optional<std::string> decode_ascii_prefix(const Packet& p, std::uint8_t command,
                                               std::size_t length, bool exact) {
  if (p.error || p.command != command || p.payload.size() < length ||
      (exact && p.payload.size() != length) || length == 0)
    return std::nullopt;
  for (std::size_t i = 0; i < length; ++i)
    if (p.payload[i] < 32 || p.payload[i] > 126)
      return std::nullopt;
  return std::string(p.payload.begin(), p.payload.begin() + length);
}
namespace {
std::uint16_t u16(const std::vector<std::uint8_t>& p, std::size_t at) {
  return std::uint16_t(p[at]) | (std::uint16_t(p[at + 1]) << 8);
}
std::uint32_t u32(const std::vector<std::uint8_t>& p, std::size_t at) {
  return std::uint32_t(u16(p, at)) | (std::uint32_t(u16(p, at + 2)) << 16);
}
}  // namespace
std::optional<Ident> decode_ident(const Packet& p) {
  if (p.error || p.command != kIdent || p.payload.size() != 7)
    return std::nullopt;
  return Ident{p.payload[0], p.payload[1], p.payload[2], u32(p.payload, 3)};
}
std::optional<Status> decode_status(const Packet& p, bool cleanflight_2_4) {
  // CLFL_v2.4.1 MSP_STATUS adds load, reserved cycle time, extended mode
  // count and arming-disable flags. Never guess this layout on unknown firmware.
  if (p.error || p.command != kStatus ||
      (cleanflight_2_4 ? p.payload.size() != 21 || p.payload[15] != 0 || p.payload[16] > 32
                       : p.payload.size() != 11))
    return std::nullopt;
  return Status{u16(p.payload, 0), u16(p.payload, 2), u16(p.payload, 4),
                u32(p.payload, 6), p.payload[10],     cleanflight_2_4 ? u32(p.payload, 17) : 0};
}
std::optional<Analog> decode_analog(const Packet& p) {
  if (p.error || p.command != kAnalog || p.payload.size() != 7)
    return std::nullopt;
  return Analog{p.payload[0], u16(p.payload, 1), u16(p.payload, 3), u16(p.payload, 5)};
}
std::vector<std::string> arming_disable_reasons(std::uint32_t flags) {
  // Cleanflight CLFL_v2.4.1 src/main/fc/runtime_config.h, armingDisableFlags_e.
  static constexpr const char* names[] = {"NO_GYRO",
                                          "FAILSAFE",
                                          "RX_FAILSAFE",
                                          "BAD_RX_RECOVERY",
                                          "BOXFAILSAFE",
                                          "RUNAWAY_TAKEOFF",
                                          "THROTTLE",
                                          "ANGLE",
                                          "BOOT_GRACE_TIME",
                                          "NOPREARM",
                                          "LOAD",
                                          "CALIBRATING",
                                          "CLI",
                                          "CMS_MENU",
                                          "OSD_MENU",
                                          "BST",
                                          "MSP",
                                          "PARALYZE",
                                          "GPS",
                                          "ARM_SWITCH"};
  std::vector<std::string> reasons;
  for (unsigned bit = 0; bit < 32; ++bit)
    if (flags & (std::uint32_t{1} << bit))
      reasons.emplace_back(bit < 20 ? names[bit] : "UNKNOWN_BIT_" + std::to_string(bit));
  return reasons;
}
std::optional<Attitude> decode_attitude(const Packet& p) {
  if (p.error || p.command != kAttitude || p.payload.size() != 6)
    return std::nullopt;
  constexpr double radians = 3.14159265358979323846 / 180.;
  return Attitude{{static_cast<std::int16_t>(u16(p.payload, 0)) * radians / 10.,
                   static_cast<std::int16_t>(u16(p.payload, 2)) * radians / 10.,
                   static_cast<std::int16_t>(u16(p.payload, 4)) * radians}};
}
std::optional<RawImu> decode_raw_imu(const Packet& p) {
  if (p.error || p.command != kRawImu || p.payload.size() != 18)
    return std::nullopt;
  RawImu result;
  for (std::size_t i = 0; i < 3; ++i) {
    result.acceleration[i] = static_cast<std::int16_t>(u16(p.payload, 2 * i));
    result.gyro[i] = static_cast<std::int16_t>(u16(p.payload, 6 + 2 * i));
    result.magnetic[i] = static_cast<std::int16_t>(u16(p.payload, 12 + 2 * i));
  }
  return result;
}
std::optional<std::vector<std::uint16_t>> decode_rc(const Packet& p) {
  if (p.error || p.command != kRc || p.payload.size() < 8 || p.payload.size() > 36 ||
      p.payload.size() % 2)
    return std::nullopt;
  std::vector<std::uint16_t> result;
  result.reserve(p.payload.size() / 2);
  for (std::size_t i = 0; i < p.payload.size(); i += 2) {
    const auto value = u16(p.payload, i);
    if (value < 750 || value > 2250)
      return std::nullopt;
    result.push_back(value);
  }
  return result;
}
std::vector<std::uint8_t> encode_rc_channels(const std::array<std::uint16_t, 8>& channels) {
  std::vector<std::uint8_t> payload;
  payload.reserve(16);
  for (const auto value : channels) {
    if (value < 900 || value > 2100)
      throw std::invalid_argument("RC channel outside verified bound");
    payload.push_back(value & 255);
    payload.push_back(value >> 8);
  }
  return encode(kSetRawRc, payload);
}
std::vector<std::uint8_t> encode(const std::uint8_t command,
                                 const std::vector<std::uint8_t>& payload) {
  if (payload.size() > 255)
    throw std::invalid_argument("MSP v1 payload exceeds 255 bytes");
  const auto length = static_cast<std::uint8_t>(payload.size());
  std::uint8_t checksum = length ^ command;
  std::vector<std::uint8_t> result{'$', 'M', '<', length, command};
  result.reserve(payload.size() + 6);
  for (const auto byte : payload) {
    result.push_back(byte);
    checksum ^= byte;
  }
  result.push_back(checksum);
  return result;
}
std::vector<std::uint8_t> encode_raw_rc(const std::array<std::uint16_t, 4>& channels) {
  std::vector<std::uint8_t> payload;
  payload.reserve(8);
  for (const auto value : channels) {
    if (value < 900 || value > 2100)
      throw std::invalid_argument("RC channel outside verified bound");
    payload.push_back(static_cast<std::uint8_t>(value & 0xff));
    payload.push_back(static_cast<std::uint8_t>(value >> 8));
  }
  return encode(kSetRawRc, payload);
}
void Parser::reset() noexcept {
  state_ = State::kDollar;
  length_ = checksum_ = 0;
  error_ = false;
  packet_ = {};
}
std::optional<Packet> Parser::push(const std::uint8_t byte) {
  switch (state_) {
    case State::kDollar:
      if (byte == '$')
        state_ = State::kM;
      break;
    case State::kM:
      state_ = byte == 'M' ? State::kDirection : State::kDollar;
      break;
    case State::kDirection:
      error_ = byte == '!';
      state_ = (byte == '>' || error_) ? State::kLength : State::kDollar;
      break;
    case State::kLength:
      length_ = byte;
      checksum_ = byte;
      packet_.payload.clear();
      state_ = State::kCommand;
      break;
    case State::kCommand:
      packet_.command = byte;
      checksum_ ^= byte;
      state_ = length_ ? State::kPayload : State::kChecksum;
      break;
    case State::kPayload:
      packet_.payload.push_back(byte);
      checksum_ ^= byte;
      if (packet_.payload.size() == length_)
        state_ = State::kChecksum;
      break;
    case State::kChecksum:
      if (byte == checksum_) {
        auto complete = packet_;
        complete.error = error_;
        reset();
        return complete;
      }
      ++invalid_packets_;
      reset();
      break;
  }
  return std::nullopt;
}
}  // namespace robotics::msp
