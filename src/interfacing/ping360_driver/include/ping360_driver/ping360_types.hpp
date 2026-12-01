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

#include <cstdint>
#include <optional>
#include <vector>

namespace ping360_driver
{

constexpr uint16_t kGradiansPerTurn = 400;  // head turns in gradians, 400 to a full circle
constexpr double kSampleTickSeconds = 25e-9;  // sample period is counted in ticks of 25ns
constexpr uint16_t kMaxSamples = 1200;  // most samples one ping can return

struct Ping360Settings
{
  uint16_t angle_grad{0};
  uint8_t gain_setting{0};
  uint16_t sample_period_ticks{0};
  uint16_t number_of_samples{0};
  uint16_t transmit_frequency_khz{750};
};

struct Ping360Ping
{
  Ping360Settings settings;
  std::vector<uint8_t> intensities;
};

class PingSource
{
public:
  virtual ~PingSource() = default;

  virtual std::optional<Ping360Ping> ping(const Ping360Settings & settings) = 0;
};

}  // namespace ping360_driver
