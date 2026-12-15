#ifndef NAV_BRIDGE_RELAY__WIRE_PROTOCOL_HPP_
#define NAV_BRIDGE_RELAY__WIRE_PROTOCOL_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace nav_bridge_relay
{
constexpr uint8_t kWireVersion = 1;
constexpr uint8_t kCdrEncoding = 0;
constexpr size_t kWireHeaderSize = 10;
constexpr uint32_t kMaxPayloadSize = 64U * 1024U * 1024U;

struct WireHeader
{
  uint8_t version{kWireVersion};
  uint8_t encoding{kCdrEncoding};
  uint8_t topic_id{0};
  uint8_t flags{0};
  uint32_t payload_len{0};
};

inline std::array<uint8_t, kWireHeaderSize> encodeHeader(const WireHeader & header)
{
  if (header.payload_len > kMaxPayloadSize) {
    throw std::length_error("wire payload exceeds maximum size");
  }
  return {{0x4E, 0x42, header.version, header.encoding, header.topic_id, header.flags,
    static_cast<uint8_t>((header.payload_len >> 24U) & 0xFFU),
    static_cast<uint8_t>((header.payload_len >> 16U) & 0xFFU),
    static_cast<uint8_t>((header.payload_len >> 8U) & 0xFFU),
    static_cast<uint8_t>(header.payload_len & 0xFFU)}};
}

inline bool decodeHeader(const uint8_t * bytes, size_t size, WireHeader & header)
{
  if (bytes == nullptr || size != kWireHeaderSize || bytes[0] != 0x4E || bytes[1] != 0x42 ||
    bytes[2] != kWireVersion)
  {
    return false;
  }
  const uint32_t payload_len = (static_cast<uint32_t>(bytes[6]) << 24U) |
    (static_cast<uint32_t>(bytes[7]) << 16U) |
    (static_cast<uint32_t>(bytes[8]) << 8U) | static_cast<uint32_t>(bytes[9]);
  if (payload_len > kMaxPayloadSize) {
    return false;
  }
  header.version = bytes[2];
  header.encoding = bytes[3];
  header.topic_id = bytes[4];
  header.flags = bytes[5];
  header.payload_len = payload_len;
  return true;
}
}  // namespace nav_bridge_relay

#endif  // NAV_BRIDGE_RELAY__WIRE_PROTOCOL_HPP_
