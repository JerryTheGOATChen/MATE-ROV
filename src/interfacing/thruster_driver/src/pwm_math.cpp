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

#include "thruster_driver/pwm_math.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace thruster_driver
{

std::optional<std::string> validate(const ThrustCurve & curve, double neutral_us)
{
  if (curve.force_n.size() < 2 || curve.force_n.size() != curve.pulse_us.size()) {
    return "the thrust curve needs at least two points, and as many forces as pulse widths";
  }
  for (std::size_t i = 1; i < curve.force_n.size(); ++i) {
    if (curve.force_n[i] <= curve.force_n[i - 1]) {
      return "the thrust curve's forces must be strictly increasing";
    }
    if (curve.pulse_us[i] < curve.pulse_us[i - 1]) {
      return "the thrust curve's pulse widths must not decrease";
    }
  }
  // Zero force must mean a stopped thruster, or a "stop" upstream would still spin it
  if (std::abs(force_to_pulse_us(curve, 0.0) - neutral_us) > 1e-6) {
    return "the thrust curve must pass through 0 N at the neutral pulse width";
  }
  return std::nullopt;
}

std::optional<std::string> validate(const ThrusterConfig & config)
{
  if (config.channels.empty()) {
    return "there must be at least one thruster";
  }
  if (config.reversed.size() != config.channels.size()) {
    return "reversed needs one entry per channel";
  }
  if (!(config.min_us < config.neutral_us && config.neutral_us < config.max_us)) {
    return "pulse widths must satisfy min_us < neutral_us < max_us";
  }
  for (std::size_t i = 0; i < config.channels.size(); ++i) {
    if (config.channels[i] < 0) {
      return "PWM channels can't be negative";
    }
    // Thrusters on one line always get the same pulse, so they must turn a force into a pulse the same way
    for (std::size_t j = 0; j < i; ++j) {
      if (config.channels[j] == config.channels[i] && config.reversed[j] != config.reversed[i]) {
        return "thrusters " + std::to_string(j) + " and " + std::to_string(i) + " share channel " +
               std::to_string(config.channels[i]) + " but only one of them is reversed";
      }
    }
  }
  return validate(config.curve, config.neutral_us);
}

double force_to_pulse_us(const ThrustCurve & curve, double force_n)
{
  const auto & f = curve.force_n;
  const auto & p = curve.pulse_us;
  if (force_n <= f.front()) {
    return p.front();
  }
  if (force_n >= f.back()) {
    return p.back();
  }
  // First point with a force above force_n; the segment is [i - 1, i]
  const auto i = static_cast<std::size_t>(std::upper_bound(f.begin(), f.end(), force_n) - f.begin());
  const double t = (force_n - f[i - 1]) / (f[i] - f[i - 1]);
  return p[i - 1] + t * (p[i] - p[i - 1]);
}

std::optional<std::string> shared_channel_conflict(const ThrusterConfig & config, const std::vector<double> & forces_n)
{
  // The allocator copies one number to every thruster in a group, so anything above rounding is a real mismatch
  constexpr double kToleranceN = 1e-6;
  if (forces_n.size() != config.channels.size()) {
    return std::nullopt;  // pulses_for and the node handle a wrong count on their own
  }
  for (std::size_t i = 0; i < forces_n.size(); ++i) {
    for (std::size_t j = 0; j < i; ++j) {
      if (config.channels[j] == config.channels[i] && std::abs(forces_n[j] - forces_n[i]) > kToleranceN) {
        return "thrusters " + std::to_string(j) + " and " + std::to_string(i) + " share channel " +
               std::to_string(config.channels[i]) + " but were given different forces; put them in one " +
               "thrust_allocator group";
      }
    }
  }
  return std::nullopt;
}

std::vector<double> pulses_for(const ThrusterConfig & config, const std::vector<double> & forces_n, bool stop)
{
  std::vector<double> pulses(config.channels.size(), config.neutral_us);
  if (stop || forces_n.size() != config.channels.size() || shared_channel_conflict(config, forces_n)) {
    return pulses;
  }
  for (std::size_t i = 0; i < pulses.size(); ++i) {
    // A NaN force would interpolate to NaN; treat it as no command
    if (!std::isfinite(forces_n[i])) {
      return std::vector<double>(config.channels.size(), config.neutral_us);
    }
    const double force = config.reversed[i] ? -forces_n[i] : forces_n[i];
    pulses[i] = std::clamp(force_to_pulse_us(config.curve, force), config.min_us, config.max_us);
  }
  return pulses;
}

}  // namespace thruster_driver
