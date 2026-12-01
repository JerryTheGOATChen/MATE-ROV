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

#include "ping360_driver/ping360_types.hpp"

namespace ping360_driver
{

struct FakeScene
{
  double wall_range_m{4.0};
  uint16_t post_angle_grad{100};
  double post_range_m{2.0};
  double speed_of_sound{1500.0};
};

class FakePing360 : public PingSource
{
public:
  static constexpr uint8_t kBackground = 5;
  static constexpr uint8_t kWall = 200;
  static constexpr uint8_t kPost = 255;

  static constexpr double kTargetThicknessM = 0.05;

  explicit FakePing360(FakeScene scene = {});

  std::optional<Ping360Ping> ping(const Ping360Settings & settings) override;

private:
  FakeScene scene_;
};

}  // namespace ping360_driver
