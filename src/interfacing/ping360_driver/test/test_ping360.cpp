#include <chrono>
#include <memory>
#include <stdexcept>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "fakes/fake_ping360_stream.hpp"
#include "ping360_driver/conversions.hpp"
#include "ping360_driver/fake_ping360.hpp"
#include "ping360_driver/ping360.hpp"
#include "ping360_driver/ping_protocol.hpp"

using ping360_driver::FakePing360;
using ping360_driver::Ping360;
using ping360_driver::Ping360Settings;
using ping360_driver::read_le;
using ping360_driver::sample_period_for_range;
using ping360_driver::test::FakePing360Stream;
using ping360_driver::test::SimulatedPing360;

namespace
{

// Short, so a test that expects no reply does not wait the real 4 s
constexpr auto kTestTimeout = std::chrono::milliseconds(100);

Ping360 open(const std::shared_ptr<SimulatedPing360> & device)
{
  return Ping360(std::make_unique<FakePing360Stream>(device), kTestTimeout);
}

Ping360Settings settings_at(uint16_t angle_grad)
{
  Ping360Settings settings;
  settings.angle_grad = angle_grad;
  settings.gain_setting = 1;
  settings.transmit_duration_us = 50;
  settings.number_of_samples = 1200;
  settings.sample_period_ticks = sample_period_for_range(10.0, 1200, 1500.0);
  return settings;
}

}  // namespace

TEST_CASE("Ping360 checks what it is talking to", "[ping360]")
{
  auto device = std::make_shared<SimulatedPing360>();

  SECTION("A Ping360 opens")
  {
    REQUIRE_NOTHROW(open(device));
  }

  SECTION("A silent device does not")
  {
    device->answers = false;
    REQUIRE_THROWS_AS(open(device), std::runtime_error);
  }

  SECTION("Nor does a Ping2 on the wrong port")
  {
    device->device_type = 1;
    REQUIRE_THROWS_AS(open(device), std::runtime_error);
  }
}

TEST_CASE("Ping360 takes pings", "[ping360]")
{
  auto device = std::make_shared<SimulatedPing360>();
  auto ping360 = open(device);

  SECTION("It sends one transducer message with the settings asked for")
  {
    REQUIRE(ping360.ping(settings_at(100)).has_value());
    REQUIRE(device->transducer_count == 1);
    const auto & sent = device->last_transducer;
    REQUIRE(read_le(sent, 0, 1) == 1);  // mode
    REQUIRE(read_le(sent, 2, 2) == 100);  // angle
    REQUIRE(read_le(sent, 6, 2) == 444);  // sample period
    REQUIRE(read_le(sent, 12, 1) == 1);  // transmit
  }

  SECTION("It returns the device's echoes for that angle")
  {
    const auto reply = ping360.ping(settings_at(100));
    REQUIRE(reply.has_value());
    REQUIRE(reply->settings.angle_grad == 100);
    REQUIRE(reply->intensities == FakePing360().ping(settings_at(100))->intensities);
  }

  SECTION("It skips a late reply for another angle")
  {
    device->sends_stale_reply_first = true;
    const auto reply = ping360.ping(settings_at(100));
    REQUIRE(reply.has_value());
    REQUIRE(reply->settings.angle_grad == 100);
    REQUIRE(reply->intensities.front() != 99);  // the stale reply's made-up data
  }

  SECTION("No reply in time is no ping")
  {
    device->answers = false;
    REQUIRE_FALSE(ping360.ping(settings_at(100)).has_value());
  }

  SECTION("A refusal is reported")
  {
    device->refuses_pings = true;
    REQUIRE_THROWS_AS(ping360.ping(settings_at(100)), std::runtime_error);
  }
}

TEST_CASE("Destroying a Ping360 closes its stream", "[ping360]")
{
  auto device = std::make_shared<SimulatedPing360>();
  {
    auto ping360 = open(device);
  }
  REQUIRE(device->closed);
}
