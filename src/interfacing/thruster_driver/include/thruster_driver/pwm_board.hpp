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
#include <filesystem>
#include <vector>

namespace thruster_driver
{

/// Something that outputs servo-style PWM. The node only talks to this, so the hardware can be swapped.
class PwmBoard
{
public:
  virtual ~PwmBoard() = default;

  /// Sets one channel's pulse width. The board keeps sending it until it's told something else.
  /// @throws std::system_error if the hardware can't be reached
  virtual void set_pulse_us(int channel, double pulse_us) = 0;
};

/// Remembers the last pulse width of each channel instead of driving hardware. For tests and for running without a Pi.
class FakePwmBoard : public PwmBoard
{
public:
  void set_pulse_us(int channel, double pulse_us) override;

  /// The last pulse width per channel, indexed by channel; 0 for a channel never set.
  const std::vector<double> & pulses() const
  {
    return pulses_;
  }

private:
  std::vector<double> pulses_;
};

/**
 * @brief Hardware PWM through Linux sysfs (/sys/class/pwm/pwmchipN), such as the Raspberry Pi 5's four channels.
 *
 * An enabled channel keeps sending its last pulse width until told otherwise, even after this process dies.
 */
class SysfsPwmBoard : public PwmBoard
{
public:
  /// Exports and enables every channel in `channels` with no pulses, stopping anything an earlier crash left running.
  /// @throws std::system_error if a file can't be written, std::invalid_argument for a bad channel or frequency
  SysfsPwmBoard(std::filesystem::path chip, const std::vector<int> & channels, double frequency_hz);

  /// @throws std::invalid_argument for a channel that wasn't set up, or a pulse longer than the period
  void set_pulse_us(int channel, double pulse_us) override;

private:
  std::filesystem::path channel_dir(int channel) const;

  std::filesystem::path chip_;
  std::vector<int> channels_;
  int64_t period_ns_{0};
};

}  // namespace thruster_driver
