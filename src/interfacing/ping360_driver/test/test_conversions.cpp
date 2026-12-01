// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cmath>
#include <stdexcept>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "ping360_driver/conversions.hpp"
#include "ping360_driver/ping360_types.hpp"

using Catch::Matchers::WithinAbs;
using marine_acoustic_msgs::msg::SonarImageData;
using ping360_driver::gradians_to_radians;
using ping360_driver::next_angle;
using ping360_driver::Ping360Ping;
using ping360_driver::sample_period_for_range;
using ping360_driver::sample_range_m;
using ping360_driver::to_raw_sonar_image;

TEST_CASE("gradians_to_radians uses 400 gradians to a circle", "[conversions]")
{
  REQUIRE_THAT(gradians_to_radians(0), WithinAbs(0.0, 1e-12));
  REQUIRE_THAT(gradians_to_radians(100), WithinAbs(M_PI / 2.0, 1e-12));
  REQUIRE_THAT(gradians_to_radians(200), WithinAbs(M_PI, 1e-12));
  REQUIRE_THAT(gradians_to_radians(399), WithinAbs(2.0 * M_PI * 399.0 / 400.0, 1e-12));
}

TEST_CASE("next_angle wraps past 399", "[conversions]")
{
  REQUIRE(next_angle(0, 1) == 1);
  REQUIRE(next_angle(399, 1) == 0);
  REQUIRE(next_angle(398, 5) == 3);
}

TEST_CASE("sample_period_for_range spreads the samples over the range", "[conversions]")
{
  // 2 * 10 m / 1500 m/s = 13.33 ms round trip; / 1200 samples / 25 ns = 444.4 ticks
  REQUIRE(sample_period_for_range(10.0, 1200, 1500.0) == 444);

  SECTION("The last sample lands at the range asked for")
  {
    const uint16_t ticks = sample_period_for_range(10.0, 1200, 1500.0);
    REQUIRE_THAT(sample_range_m(1200, ticks, 1500.0), WithinAbs(10.0, 0.01));
  }

  SECTION("Nonsense inputs are rejected")
  {
    REQUIRE_THROWS_AS(sample_period_for_range(0.0, 1200, 1500.0), std::invalid_argument);
    REQUIRE_THROWS_AS(sample_period_for_range(10.0, 0, 1500.0), std::invalid_argument);
    REQUIRE_THROWS_AS(sample_period_for_range(10.0, 1200, -1.0), std::invalid_argument);
    // 1 km in one sample is far more than 65535 ticks
    REQUIRE_THROWS_AS(sample_period_for_range(1000.0, 1, 1500.0), std::invalid_argument);
  }
}

TEST_CASE("sample_range_m halves the distance the sound travels", "[conversions]")
{
  REQUIRE_THAT(sample_range_m(0, 444, 1500.0), WithinAbs(0.0, 1e-12));
  // 1000 ticks = 25 us; sound goes 37.5 mm in that time, so the target is 18.75 mm away
  REQUIRE_THAT(sample_range_m(1, 1000, 1500.0), WithinAbs(0.01875, 1e-9));
}

TEST_CASE("to_raw_sonar_image makes a one-beam image", "[conversions]")
{
  Ping360Ping ping;
  ping.settings.angle_grad = 100;
  ping.settings.sample_period_ticks = 444;
  ping.settings.number_of_samples = 3;
  ping.settings.transmit_frequency_khz = 750;
  ping.intensities = {1, 2, 3};

  const auto msg = to_raw_sonar_image(ping, 1500.0);
  REQUIRE(msg.samples_per_beam == 3);
  REQUIRE(msg.image.beam_count == 1);
  REQUIRE(msg.image.dtype == SonarImageData::DTYPE_UINT8);
  REQUIRE(msg.image.data == std::vector<uint8_t>{1, 2, 3});
  REQUIRE(msg.rx_angles.size() == 1);
  REQUIRE_THAT(msg.rx_angles[0], WithinAbs(M_PI / 2.0, 1e-6));
  REQUIRE_THAT(msg.sample_rate, WithinAbs(1.0 / (444 * 25e-9), 1.0));
  REQUIRE_THAT(msg.ping_info.frequency, WithinAbs(750000.0, 1e-3));
  REQUIRE_THAT(msg.ping_info.sound_speed, WithinAbs(1500.0, 1e-3));
}
