#include "ping360_driver/ping360.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ping360_driver/ping360_messages.hpp"

namespace ping360_driver
{

Ping360::Ping360(std::unique_ptr<ByteStream> stream, std::chrono::milliseconds reply_timeout)
: stream_(std::move(stream))
, reply_timeout_(reply_timeout)
{
  // Ask if device is Ping360 (so that it isn't Ping2)
  std::vector<uint8_t> request;
  append_le(request, ping_id::kDeviceInformation, 2);
  stream_->write(encode_ping_message(ping_id::kGeneralRequest, request));

  const auto deadline = std::chrono::steady_clock::now() + reply_timeout_;
  while (const auto message = next_message(deadline)) {
    if (message->id != ping_id::kDeviceInformation || message->payload.empty()) {
      continue;
    }

    const uint8_t device_type = message->payload[0];
    if (device_type != kPing360DeviceType) {
      throw std::runtime_error("the device is not a Ping360 (device type " + std::to_string(device_type) + ")");
    }
    return;
  }
  throw std::runtime_error("the device did not answer to a device information request");
}

std::optional<Ping360Ping> Ping360::ping(const Ping360Settings & settings)
{
  stream_->write(encode_transducer(settings));

  const auto deadline = std::chrono::steady_clock::now() + reply_timeout_;
  while (const auto message = next_message(deadline)) {
    if (
      message->id == ping_id::kNack && message->payload.size() >= 2 &&
      read_le(message->payload, 0, 2) == ping_id::kTransducer)
    {
      std::string reason(message->payload.begin() + 2, message->payload.end());
      reason.erase(std::find(reason.begin(), reason.end(), '\0'), reason.end());
      throw std::runtime_error("the Ping360 refused the ping: " + reason);
    }

    auto reply = decode_device_data(*message);
    if (reply && reply->settings.angle_grad == settings.angle_grad) {
      return reply;
    }
  }
  return std::nullopt;
}

std::optional<PingMessage> Ping360::next_message(std::chrono::steady_clock::time_point deadline)
{
  uint8_t buffer[256];
  while (true) {
    while (!unparsed_.empty()) {
      const uint8_t byte = unparsed_.front();
      unparsed_.pop_front();
      if (auto message = parser_.feed(byte)) {
        return message;
      }
    }

    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return std::nullopt;
    }

    const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - now);
    const std::size_t count = stream_->read(buffer, sizeof(buffer), remaining);
    unparsed_.insert(unparsed_.end(), buffer, buffer + count);
  }
}

}  // namespace ping360_driver
