#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace ping360_driver
{

namespace ping_id
{
constexpr uint16_t kNack = 2;
constexpr uint16_t kDeviceInformation = 4;
constexpr uint16_t kGeneralRequest = 6;
constexpr uint16_t kDeviceData = 2300;
constexpr uint16_t kTransducer = 2601;
}  // namespace ping_id

struct PingMessage
{
  uint16_t id;
  std::vector<uint8_t> payload;
};

void append_le(std::vector<uint8_t> & bytes, uint32_t value, std::size_t size);

uint32_t read_le(const std::vector<uint8_t> & bytes, std::size_t offset, std::size_t size);

std::vector<uint8_t> encode_ping_message(uint16_t id, const std::vector<uint8_t> & payload = {});

class PingParser
{
public:
  std::optional<PingMessage> feed(uint8_t byte);

private:
  std::vector<uint8_t> frame_;
};

class ByteStream
{
public:
  virtual ~ByteStream() = default;

  virtual void write(const std::vector<uint8_t> & data) = 0;

  virtual std::size_t read(uint8_t * data, std::size_t size, std::chrono::milliseconds timeout) = 0;
};

}  // namespace ping360_driver
