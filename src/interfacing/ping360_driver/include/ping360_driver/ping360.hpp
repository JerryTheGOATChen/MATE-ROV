#pragma once

#include <chrono>
#include <deque>
#include <memory>
#include <optional>

#include "ping360_driver/ping360_types.hpp"
#include "ping360_driver/ping_protocol.hpp"

namespace ping360_driver
{

class Ping360 : public PingSource
{
public:
  // Docs say the Ping360's reply timeout is 4 seconds, so we use that as a default.
  static constexpr std::chrono::milliseconds kDefaultreplyTimeout{4000};

  // @throws std::runtime_error if the device does not answer of is not a Ping360
  // std::system_error on a stream failure
  explicit Ping360(std::unique_ptr<ByteStream> stream, std::chrono::milliseconds reply_timeout = kDefaultreplyTimeout);

  // Sends a transucer message, waits for device_data reply for given angle
  // @throws std::runtime_error if the device refuses
  // @throws std::system_error on a stream failure
  std::optional<Ping360Ping> ping(const Ping360Settings & settings) override;

private:
  // Next whole message from the device, empty once 'deadline' passes
  std::optional<PingMessage> next_message(std::chrono::steady_clock::time_point deadline);

  std::unique_ptr<ByteStream> stream_;
  std::chrono::milliseconds reply_timeout_;
  PingParser parser_;
  std::deque<uint8_t> unparsed_;
};

}  // namespace ping360_driver
