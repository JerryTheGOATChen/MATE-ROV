#include <cstdint>
#include <optional>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "ping360_driver/ping360_messages.hpp"
#include "ping360_driver/ping_protocol.hpp"

using ping360_driver::append_le;
using ping360_driver::decode_device_data;
using ping360_driver::encode_ping_message;
using ping360_driver::encode_transducer;
using ping360_driver::Ping360Settings;
using ping360_driver::PingMessage;
using ping360_driver::PingParser;
namespace ping_id = ping360_driver::ping_id;

namespace
{

/// Feeds every byte to the parser; returns the messages they completed.
std::vector<PingMessage> parse_all(PingParser & parser, const std::vector<uint8_t> & bytes)
{
  std::vector<PingMessage> messages;
  for (const uint8_t byte : bytes) {
    if (auto message = parser.feed(byte)) {
      messages.push_back(*message);
    }
  }
  return messages;
}

}  // namespace

TEST_CASE("encode_ping_message matches the protocol docs' example", "[protocol]")
{
  // The docs' example: a general_request (id 6) for protocol_version (id 5)
  const std::vector<uint8_t> expected{0x42, 0x52, 0x02, 0x00, 0x06, 0x00, 0x00, 0x00, 0x05, 0x00, 0xa1, 0x00};
  REQUIRE(encode_ping_message(6, {0x05, 0x00}) == expected);
}

TEST_CASE("encode_transducer lays out the fields as the docs say", "[messages]")
{
  Ping360Settings settings;
  settings.angle_grad = 100;
  settings.gain_setting = 1;
  settings.transmit_duration_us = 50;
  settings.sample_period_ticks = 444;
  settings.transmit_frequency_khz = 750;
  settings.number_of_samples = 1200;

  // Worked out by hand: each number in little-endian, so 444 = 0x01BC goes as BC 01
  const std::vector<uint8_t> expected{
    0x42,
    0x52,  // "BR"
    0x0E,
    0x00,  // payload length 14
    0x29,
    0x0A,  // id 2601 = 0x0A29
    0x00,
    0x00,  // source and destination
    0x01,  // mode: 1 for Ping360
    0x01,  // gain_setting
    0x64,
    0x00,  // angle 100
    0x32,
    0x00,  // transmit_duration 50
    0xBC,
    0x01,  // sample_period 444
    0xEE,
    0x02,  // transmit_frequency 750
    0xB0,
    0x04,  // number_of_samples 1200
    0x01,  // transmit
    0x00,  // reserved
    0xCF,
    0x03,  // checksum: the sum of every byte above, 975 = 0x03CF
  };
  REQUIRE(encode_transducer(settings) == expected);

  SECTION("Without transmit, only the transmit byte and the checksum change")
  {
    const auto frame = encode_transducer(settings, false);
    REQUIRE(frame[20] == 0x00);
    REQUIRE(frame[22] == 0xCE);
  }
}

TEST_CASE("decode_device_data reads a reply", "[messages]")
{
  std::vector<uint8_t> payload;
  append_le(payload, 1, 1);  // mode
  append_le(payload, 2, 1);  // gain_setting
  append_le(payload, 399, 2);  // angle
  append_le(payload, 50, 2);  // transmit_duration
  append_le(payload, 444, 2);  // sample_period
  append_le(payload, 750, 2);  // transmit_frequency
  append_le(payload, 3, 2);  // number_of_samples
  append_le(payload, 3, 2);  // data_length
  payload.insert(payload.end(), {10, 20, 30});

  SECTION("Every field and the data come back")
  {
    const auto ping = decode_device_data(PingMessage{ping_id::kDeviceData, payload});
    REQUIRE(ping.has_value());
    REQUIRE(ping->settings.gain_setting == 2);
    REQUIRE(ping->settings.angle_grad == 399);
    REQUIRE(ping->settings.transmit_duration_us == 50);
    REQUIRE(ping->settings.sample_period_ticks == 444);
    REQUIRE(ping->settings.transmit_frequency_khz == 750);
    REQUIRE(ping->settings.number_of_samples == 3);
    REQUIRE(ping->intensities == std::vector<uint8_t>{10, 20, 30});
  }

  SECTION("Another message is not a reply")
  {
    REQUIRE_FALSE(decode_device_data(PingMessage{ping_id::kTransducer, payload}).has_value());
  }

  SECTION("A reply whose data_length disagrees with its size is rejected")
  {
    payload.pop_back();
    REQUIRE_FALSE(decode_device_data(PingMessage{ping_id::kDeviceData, payload}).has_value());
  }

  SECTION("A reply too short for its fixed fields is rejected")
  {
    payload.resize(10);
    REQUIRE_FALSE(decode_device_data(PingMessage{ping_id::kDeviceData, payload}).has_value());
  }
}

TEST_CASE("PingParser finds messages in a byte stream", "[protocol]")
{
  PingParser parser;
  const auto frame = encode_ping_message(ping_id::kDeviceData, {1, 2, 3});

  SECTION("A frame decodes to its id and payload")
  {
    const auto messages = parse_all(parser, frame);
    REQUIRE(messages.size() == 1);
    REQUIRE(messages[0].id == ping_id::kDeviceData);
    REQUIRE(messages[0].payload == std::vector<uint8_t>{1, 2, 3});
  }

  SECTION("Bytes before the frame are skipped")
  {
    std::vector<uint8_t> bytes{0x00, 'B', 0x13, 0xFF};
    bytes.insert(bytes.end(), frame.begin(), frame.end());
    REQUIRE(parse_all(parser, bytes).size() == 1);
  }

  SECTION("A frame with a bad checksum is dropped, and the next one still decodes")
  {
    auto corrupted = frame;
    corrupted[9] ^= 0xFF;  // damage a payload byte
    corrupted.insert(corrupted.end(), frame.begin(), frame.end());
    const auto messages = parse_all(parser, corrupted);
    REQUIRE(messages.size() == 1);
    REQUIRE(messages[0].payload == std::vector<uint8_t>{1, 2, 3});
  }
}
