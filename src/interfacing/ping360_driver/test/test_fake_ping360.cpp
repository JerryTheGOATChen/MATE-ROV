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

#include <cstddef>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "ping360_driver/conversions.hpp"
#include "ping360_driver/fake_ping360.hpp"

using Catch::Matchers::WithinAbs;
using ping360_driver::FakePing360;
using ping360_driver::Ping360Settings;
using ping360_driver::sample_period_for_range;
using ping360_driver::sample_range_m;

namespace
{

Ping360Settings settings_at(uint16_t angle_grad)
{
  Ping360Settings settings;
  settings.angle_grad = angle_grad;
  settings.number_of_samples = 1200;
  settings.sample_period_ticks = sample_period_for_range(10.0, 1200, 1500.0);
  return settings;
}

/// The ranges of the samples at least as bright as `level`.
std::vector<double> ranges_at_least(const ping360_driver::Ping360Ping & ping, uint8_t level)
{
  std::vector<double> ranges;
  for (std::size_t i = 0; i < ping.intensities.size(); ++i) {
    if (ping.intensities[i] >= level) {
      ranges.push_back(sample_range_m(i, ping.settings.sample_period_ticks, 1500.0));
    }
  }
  return ranges;
}

}  // namespace

TEST_CASE("FakePing360 echoes off its wall and post", "[fake]")
{
  FakePing360 fake;  // wall at 4 m, post at 100 gradians and 2 m

  SECTION("It returns one sample per sample asked for, with the settings it used")
  {
    const auto reply = fake.ping(settings_at(0));
    REQUIRE(reply.has_value());
    REQUIRE(reply->intensities.size() == 1200);
    REQUIRE(reply->settings.angle_grad == 0);
  }

  SECTION("Away from the post, only the wall is bright")
  {
    const auto ranges = ranges_at_least(*fake.ping(settings_at(0)), FakePing360::kWall);
    REQUIRE_FALSE(ranges.empty());
    for (const double range : ranges) {
      REQUIRE_THAT(range, WithinAbs(4.0, FakePing360::kTargetThicknessM + 1e-9));
    }
  }

  SECTION("At the post's angle, the post shows up at its range")
  {
    const auto ranges = ranges_at_least(*fake.ping(settings_at(100)), FakePing360::kPost);
    REQUIRE_FALSE(ranges.empty());
    for (const double range : ranges) {
      REQUIRE_THAT(range, WithinAbs(2.0, FakePing360::kTargetThicknessM + 1e-9));
    }
  }
}
