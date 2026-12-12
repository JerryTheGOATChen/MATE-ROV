#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "ping360_driver/ping360_types.hpp"
#include "ping360_driver/ping_protocol.hpp"

namespace ping360_driver
{

// Mode field of transducer and device data. "1 for Ping360"
constexpr uint8_t kPing360Mode = 1;
// device_information's device_type for a Ping360
constexpr uint8_t kPing360DeviceType = 2;

std::vector<uint8_t> encode_transducer(const Ping360Settings & settings, bool transmit_enabled = true);

std::optional<Ping360Ping> decode_device_data(const PingMessage & message);

}  // namespace ping360_driver
