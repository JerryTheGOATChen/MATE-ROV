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

#include "ping360_driver/fake_ping360.hpp"

#include <cmath>
#include <cstddef>
#include <optional>

#include "ping360_driver/conversions.hpp"

namespace ping360_driver
{

FakePing360::FakePing360(FakeScene scene)
: scene_(scene)
{}

std::optional<Ping360Ping> FakePing360::ping(const Ping360Settings & settings)
{
  Ping360Ping reply;
  reply.settings = settings;
  reply.intensities.assign(settings.number_of_samples, kBackground);

  for (std::size_t i = 0; i < reply.intensities.size(); ++i) {
    const double range = sample_range_m(i, settings.sample_period_ticks, scene_.speed_of_sound);
    if (std::abs(range - scene_.wall_range_m) <= kTargetThicknessM) {
      reply.intensities[i] = kWall;
    }
    if (settings.angle_grad == scene_.post_angle_grad && std::abs(range - scene_.post_range_m) <= kTargetThicknessM) {
      reply.intensities[i] = kPost;
    }
  }

  return reply;
}

}  // namespace ping360_driver
