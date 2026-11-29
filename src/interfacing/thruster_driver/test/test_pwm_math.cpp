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
#include <limits>
#include <utility>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "thruster_driver/pwm_math.hpp"

using Catch::Matchers::WithinAbs;
using thruster_driver::force_to_pulse_us;
using thruster_driver::pulses_for;
using thruster_driver::shared_channel_conflict;
using thruster_driver::ThrustCurve;
using thruster_driver::ThrusterConfig;
using thruster_driver::validate;

namespace
{

ThrustCurve test_curve()
{
  // Deadband edges at +-0.1 N, weaker in reverse than forward
  return {{-40.0, -0.1, 0.0, 0.1, 50.0}, {1100.0, 1464.0, 1500.0, 1536.0, 1900.0}};
}

ThrusterConfig test_config()
{
  ThrusterConfig config;
  config.channels = {0, 1, 2};
  config.reversed = {false, true, false};
  config.curve = test_curve();
  return config;
}

}  // namespace

TEST_CASE("force_to_pulse_us interpolates and clamps to the curve's ends", "[pwm_math]")
{
  const auto curve = test_curve();
  REQUIRE_THAT(force_to_pulse_us(curve, 0.0), WithinAbs(1500.0, 1e-9));
  REQUIRE_THAT(force_to_pulse_us(curve, 0.05), WithinAbs(1518.0, 1e-9));
  REQUIRE_THAT(force_to_pulse_us(curve, 50.0), WithinAbs(1900.0, 1e-9));
  REQUIRE_THAT(force_to_pulse_us(curve, 500.0), WithinAbs(1900.0, 1e-9));
  REQUIRE_THAT(force_to_pulse_us(curve, -500.0), WithinAbs(1100.0, 1e-9));
  REQUIRE(force_to_pulse_us(curve, -10.0) < 1464.0);
}

TEST_CASE("validate rejects curves and configs that could spin a stopped thruster", "[pwm_math]")
{
  REQUIRE_FALSE(validate(test_config()).has_value());

  auto off_neutral = test_curve();
  off_neutral.pulse_us[2] = 1510.0;
  REQUIRE(validate(off_neutral, 1500.0).has_value());

  auto unsorted = test_curve();
  std::swap(unsorted.force_n[0], unsorted.force_n[1]);
  REQUIRE(validate(unsorted, 1500.0).has_value());

  auto mixed_reversal = test_config();
  mixed_reversal.channels = {0, 1, 1};  // thrusters 1 and 2 on one line, but only 1 is reversed
  REQUIRE(validate(mixed_reversal).has_value());

  auto negative_channel = test_config();
  negative_channel.channels = {0, -1, 2};
  REQUIRE(validate(negative_channel).has_value());

  auto short_reversed = test_config();
  short_reversed.reversed = {false};
  REQUIRE(validate(short_reversed).has_value());
}

TEST_CASE("pulses_for follows the forces and flips reversed thrusters", "[pwm_math]")
{
  const auto pulses = pulses_for(test_config(), {50.0, 50.0, 0.0}, false);
  REQUIRE(pulses.size() == 3);
  REQUIRE_THAT(pulses[0], WithinAbs(1900.0, 1e-9));
  REQUIRE(pulses[1] < 1500.0);  // reversed
  REQUIRE_THAT(pulses[2], WithinAbs(1500.0, 1e-9));
}

TEST_CASE("pulses_for gives neutral on stop and on a bad forces message", "[pwm_math]")
{
  const auto config = test_config();
  const std::vector<double> neutral(3, 1500.0);
  REQUIRE(pulses_for(config, {10.0, 10.0, 10.0}, true) == neutral);
  REQUIRE(pulses_for(config, {10.0, 10.0}, false) == neutral);
  REQUIRE(pulses_for(config, {}, false) == neutral);
  REQUIRE(pulses_for(config, {10.0, std::numeric_limits<double>::quiet_NaN(), 10.0}, false) == neutral);
}

TEST_CASE("pulses_for never leaves min_us to max_us", "[pwm_math]")
{
  auto config = test_config();
  config.min_us = 1200.0;
  config.max_us = 1800.0;
  const auto pulses = pulses_for(config, {1000.0, 1000.0, -1000.0}, false);
  REQUIRE_THAT(pulses[0], WithinAbs(1800.0, 1e-9));
  REQUIRE_THAT(pulses[1], WithinAbs(1200.0, 1e-9));
  REQUIRE_THAT(pulses[2], WithinAbs(1200.0, 1e-9));
}

TEST_CASE("Thrusters on one line get one pulse, and disagreeing forces stop everything", "[pwm_math]")
{
  auto config = test_config();
  config.channels = {0, 1, 1};  // thrusters 1 and 2 wired to one signal line, like a vertical pair
  config.reversed = {false, false, false};
  REQUIRE_FALSE(validate(config).has_value());

  const auto pulses = pulses_for(config, {10.0, 20.0, 20.0}, false);
  REQUIRE(pulses[1] > 1500.0);
  REQUIRE_THAT(pulses[1], WithinAbs(pulses[2], 1e-9));

  REQUIRE(shared_channel_conflict(config, {10.0, 20.0, 19.0}).has_value());
  REQUIRE(pulses_for(config, {10.0, 20.0, 19.0}, false) == std::vector<double>(3, 1500.0));
  REQUIRE_FALSE(shared_channel_conflict(config, {10.0, 20.0, 20.0}).has_value());
}
