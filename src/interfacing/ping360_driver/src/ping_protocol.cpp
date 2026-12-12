#include "ping360_driver/ping_protocol.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace ping360_driver
{

namespace
{

constexpr uint8_t kStart1 = 'B';
constexpr uint8_t kStart2 = 'R';
constexpr std::size_t kHeaderSize = 8;
constexpr std::size_t kChecksumSize = 2;

constexpr std::size_t kMaxPayloadSize = 2048;

uint16_t checksum(const std::vector<uint8_t> & bytes, std::size_t size)
{
  uint32_t sum = 0;
  for (std::size_t i = 0; i < size; ++i) {
    sum += bytes[i];
  }
  return static_cast<uint16_t>(sum);
}

}  // namespace

void append_le(std::vector<uint8_t> & bytes, uint32_t value, std::size_t size)
{
  for (std::size_t i = 0; i < size; ++i) {
    bytes.push_back(static_cast<uint8_t>(value >> (8 * i)));
  }
}

uint32_t read_le(const std::vector<uint8_t> & bytes, std::size_t offset, std::size_t size)
{
  uint32_t value = 0;
  for (std::size_t i = 0; i < size; ++i) {
    value |= static_cast<uint32_t>(bytes[offset + i] << (8 * i));
  }

  return value;
}

std::vector<uint8_t> encode_ping_message(uint16_t id, const std::vector<uint8_t> & payload)
{
  std::vector<uint8_t> frame{kStart1, kStart2};
  append_le(frame, static_cast<uint32_t>(payload.size()), 2);
  append_le(frame, id, 2);
  frame.push_back(0);
  frame.push_back(0);
  frame.insert(frame.end(), payload.begin(), payload.end());
  append_le(frame, checksum(frame, frame.size()), kChecksumSize);
  return frame;
}

std::optional<PingMessage> PingParser::feed(uint8_t byte)
{
  frame_.push_back(byte);
  if (frame_.size() == 1) {
    if (byte != kStart1) {
      frame_.clear();
    }
    return std::nullopt;
  }
  if (frame_.size() == 2) {
    if (byte != kStart2) {
      frame_.clear();
      if (byte == kStart1) {
        frame_.push_back(byte);
      }
    }
    return std::nullopt;
  }
  if (frame_.size() < kHeaderSize) {
    return std::nullopt;
  }

  const std::size_t payload_size = read_le(frame_, 2, 2);
  if (payload_size > kMaxPayloadSize) {
    frame_.clear();
    return std::nullopt;
  }

  const std::size_t checksum_offset = kHeaderSize + payload_size;
  if (frame_.size() < checksum_offset + kChecksumSize) {
    return std::nullopt;
  }

  std::optional<PingMessage> message;
  if (read_le(frame_, checksum_offset, kChecksumSize) == checksum(frame_, checksum_offset)) {
    message = PingMessage{
      static_cast<uint16_t>(read_le(frame_, 4, 2)),
      std::vector<uint8_t>(frame_.begin() + kHeaderSize, frame_.begin() + checksum_offset)};
  }
  frame_.clear();
  return message;
}

}  // namespace ping360_driver
