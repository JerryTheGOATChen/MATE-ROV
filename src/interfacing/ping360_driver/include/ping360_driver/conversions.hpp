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

#include <cstddef>
#include <cstdint>

#include "marine_acoustic_msgs/msg/raw_sonar_image.hpp"
#include "ping360_driver/ping360_types.hpp"

namespace ping360_driver
{

double gradians_to_radians(uint16_t angle_grad);

uint16_t next_angle(uint16_t angle_grad, uint16_t step_grad);

double sample_range_m(std::size_t sample, uint16_t sample_period_ticks, double speed_of_sound);

uint16_t sample_period_for_range(double range_m, uint16_t number_of_sample, double speed_of_sound);

marine_acoustic_msgs::msg::RawSonarImage to_raw_sonar_image(const Ping360Ping & ping, double speed_of_sound);

}  // namespace ping360_driver
