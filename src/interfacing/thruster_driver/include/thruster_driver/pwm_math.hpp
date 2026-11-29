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

#pragma once

#include <optional>
#include <string>
#include <vector>

namespace thruster_driver
{

/// Measured thrust against ESC pulse width, from the thruster datasheet at our battery voltage.
/// force_n must be strictly increasing and pulse_us must never decrease.
struct ThrustCurve
{
  std::vector<double> force_n;
  std::vector<double> pulse_us;
};

/// Everything needed to turn per-thruster forces into pulse widths.
struct ThrusterConfig
{
  std::vector<int> channels;   // PWM board channel of thruster i; thrusters wired to one line share a channel
  std::vector<bool> reversed;  // true flips the sign of thruster i's force
  ThrustCurve curve;
  double neutral_us{1500.0};
  double min_us{1100.0};
  double max_us{1900.0};
};

/// Why the curve can't be used, or nothing if it can.
std::optional<std::string> validate(const ThrustCurve & curve, double neutral_us);

/// Why the config can't be used, or nothing if it can.
std::optional<std::string> validate(const ThrusterConfig & config);

/// Pulse width for a force, interpolating linearly in the curve. Forces beyond the curve get its end values.
double force_to_pulse_us(const ThrustCurve & curve, double force_n);

/// Why `forces_n` can't be sent because thrusters sharing a channel were given different forces, or nothing.
std::optional<std::string> shared_channel_conflict(const ThrusterConfig & config, const std::vector<double> & forces_n);

/// Pulse width for every thruster, in thruster order. Every thruster gets neutral when `stop` is true, when
/// `forces_n` doesn't have one finite force per thruster, or when thrusters sharing a channel disagree.
std::vector<double> pulses_for(const ThrusterConfig & config, const std::vector<double> & forces_n, bool stop);

}  // namespace thruster_driver
