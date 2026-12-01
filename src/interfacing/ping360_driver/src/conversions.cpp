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

#include "ping360_driver/conversions.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace ping360_driver
{

double gradians_to_radians(uint16_t angle_grad)
{
  return angle_grad * 2.0 * M_PI / kGradiansPerTurn;
}

uint16_t next_angle(uint16_t angle_grad, uint16_t step_grad)
{
  return static_cast<uint16_t>((angle_grad + step_grad) % kGradiansPerTurn);
}

double sample_range_m(std::size_t sample, uint16_t sample_period_ticks, double speed_of_sound)
{
  const double seconds_since_ping = sample * sample_period_ticks * kSampleTickSeconds;
  return seconds_since_ping * speed_of_sound / 2.0;
}

uint16_t sample_period_for_range(double range_m, uint16_t number_of_samples, double speed_of_sound)
{
  if (range_m <= 0.0 || number_of_samples == 0 || speed_of_sound <= 0.0) {
    throw std::invalid_argument("range, number of samples and speed of sound must be positive");
  }

  const double round_trip_s = 2.0 * range_m / speed_of_sound;
  const double ticks = round_trip_s / (number_of_samples * kSampleTickSeconds);
  const int64_t rounded = std::llround(ticks);
  if (rounded < 1 || rounded > std::numeric_limits<uint16_t>::max()) {
    throw std::invalid_argument("the sample period does not fit in 16 bits");
  }
  return static_cast<uint16_t>(rounded);
}

marine_acoustic_msgs::msg::RawSonarImage to_raw_sonar_image(const Ping360Ping & ping, double speed_of_sound)
{
  using marine_acoustic_msgs::msg::SonarImageData;

  marine_acoustic_msgs::msg::RawSonarImage msg;
  msg.ping_info.frequency = static_cast<float>(ping.settings.transmit_frequency_khz * 1000.0);
  msg.ping_info.sound_speed = static_cast<float>(speed_of_sound);
  msg.sample_rate = static_cast<float>(1.0 / (ping.settings.sample_period_ticks * kSampleTickSeconds));
  msg.samples_per_beam = static_cast<uint32_t>(ping.intensities.size());
  msg.sample0 = 0;

  const auto angle = static_cast<float>(gradians_to_radians(ping.settings.angle_grad));
  msg.tx_delays = {0.0F};
  msg.tx_angles = {angle};
  msg.rx_angles = {angle};

  msg.image.is_bigendian = false;
  msg.image.dtype = SonarImageData::DTYPE_UINT8;
  msg.image.beam_count = 1;
  msg.image.data = ping.intensities;
  return msg;
}

}  // namespace ping360_driver
