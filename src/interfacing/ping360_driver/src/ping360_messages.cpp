#include "ping360_driver/ping360_messages.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace ping360_driver
{

namespace
{

// device_data: mode, gain, angle, transmit duration, sample period, frequency
// samples, data_length
constexpr std::size_t kDataLengthOffset = 12;
constexpr std::size_t kDataOffset = 14;

}  // namespace

std::vector<uint8_t> encode_transducer(const Ping360Settings & settings, bool transmit_enabled)
{
  std::vector<uint8_t> payload;
  append_le(payload, kPing360Mode, 1);
  append_le(payload, settings.gain_setting, 1);
  append_le(payload, settings.angle_grad, 2);
  append_le(payload, settings.transmit_duration_us, 2);
  append_le(payload, settings.sample_period_ticks, 2);
  append_le(payload, settings.transmit_frequency_khz, 2);
  append_le(payload, settings.number_of_samples, 2);
  append_le(payload, transmit_enabled ? 1 : 0, 1);
  append_le(payload, 0, 1);  // reserved
  return encode_ping_message(ping_id::kTransducer, payload);
}

std::optional<Ping360Ping> decode_device_data(const PingMessage & message)
{
  const auto & payload = message.payload;
  if (message.id != ping_id::kDeviceData || payload.size() < kDataOffset) {
    return std::nullopt;
  }

  const std::size_t data_length = read_le(payload, kDataLengthOffset, 2);
  if (payload.size() < kDataOffset + data_length) {
    return std::nullopt;
  }

  // Byte 0 is the mode, which should be 1 for Ping360
  Ping360Ping ping;
  ping.settings.gain_setting = static_cast<uint8_t>(read_le(payload, 1, 1));
  ping.settings.angle_grad = static_cast<uint16_t>(read_le(payload, 2, 2));
  ping.settings.transmit_duration_us = static_cast<uint16_t>(read_le(payload, 4, 2));
  ping.settings.sample_period_ticks = static_cast<uint16_t>(read_le(payload, 6, 2));
  ping.settings.transmit_frequency_khz = static_cast<uint16_t>(read_le(payload, 8, 2));
  ping.settings.number_of_samples = static_cast<uint16_t>(read_le(payload, 10, 2));
  ping.intensities.assign(payload.begin() + kDataOffset, payload.end());
  return ping;
}

}  // namespace ping360_driver
