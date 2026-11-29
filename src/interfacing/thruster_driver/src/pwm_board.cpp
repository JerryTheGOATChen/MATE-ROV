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

#include "thruster_driver/pwm_board.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace thruster_driver
{
namespace
{

std::system_error errno_error(const std::string & what)
{
  return std::system_error(errno, std::generic_category(), what);
}

// After an export, udev takes a moment to make the new files writable
constexpr auto kExportTimeout = std::chrono::seconds(1);
constexpr auto kExportPoll = std::chrono::milliseconds(10);

/// Replaces a sysfs file's contents with `value`.
void write_file(const std::filesystem::path & path, const std::string & value)
{
  const int fd = ::open(path.c_str(), O_WRONLY | O_TRUNC | O_CLOEXEC);
  if (fd < 0) {
    throw errno_error("cannot open " + path.string());
  }
  const auto written = ::write(fd, value.data(), value.size());
  const int write_errno = errno;
  ::close(fd);
  if (written != static_cast<ssize_t>(value.size())) {
    errno = write_errno;
    throw errno_error("cannot write '" + value + "' to " + path.string());
  }
}

}  // namespace

void FakePwmBoard::set_pulse_us(int channel, double pulse_us)
{
  if (channel < 0) {
    throw std::invalid_argument("negative PWM channel");
  }
  if (static_cast<std::size_t>(channel) >= pulses_.size()) {
    pulses_.resize(static_cast<std::size_t>(channel) + 1, 0.0);
  }
  pulses_[static_cast<std::size_t>(channel)] = pulse_us;
}

SysfsPwmBoard::SysfsPwmBoard(std::filesystem::path chip, const std::vector<int> & channels, double frequency_hz)
: chip_(std::move(chip))
{
  if (!(frequency_hz > 0.0)) {
    throw std::invalid_argument("the PWM frequency must be positive");
  }
  period_ns_ = std::llround(1e9 / frequency_hz);

  // How many channels the chip has, e.g. 4 on the Pi 5
  int chip_channels = 0;
  std::ifstream npwm(chip_ / "npwm");
  if (!(npwm >> chip_channels)) {
    throw std::system_error(
      ENOENT, std::generic_category(), "cannot read " + (chip_ / "npwm").string() + "; is the PWM overlay enabled?");
  }

  for (const int channel : channels) {
    if (channel < 0 || channel >= chip_channels) {
      throw std::invalid_argument(
        chip_.string() + " has channels 0 to " + std::to_string(chip_channels - 1) + ", not " +
        std::to_string(channel));
    }
    if (std::find(channels_.begin(), channels_.end(), channel) != channels_.end()) {
      continue;  // shared by several thrusters; set up once
    }
    const auto dir = channel_dir(channel);
    if (!std::filesystem::exists(dir)) {
      write_file(chip_ / "export", std::to_string(channel));
      const auto deadline = std::chrono::steady_clock::now() + kExportTimeout;
      while (::access((dir / "duty_cycle").c_str(), W_OK) != 0) {
        if (std::chrono::steady_clock::now() > deadline) {
          throw std::system_error(EACCES, std::generic_category(), "exported " + dir.string() + " but can't write it");
        }
        std::this_thread::sleep_for(kExportPoll);
      }
    }
    // The duty cycle must never exceed the period, so drop it to 0 before changing the period
    write_file(dir / "duty_cycle", "0");
    write_file(dir / "period", std::to_string(period_ns_));
    write_file(dir / "enable", "1");
    channels_.push_back(channel);
  }
}

void SysfsPwmBoard::set_pulse_us(int channel, double pulse_us)
{
  if (std::find(channels_.begin(), channels_.end(), channel) == channels_.end()) {
    throw std::invalid_argument("PWM channel " + std::to_string(channel) + " wasn't set up");
  }
  const int64_t duty_ns = std::llround(pulse_us * 1000.0);
  if (duty_ns < 0 || duty_ns > period_ns_) {
    throw std::invalid_argument("a " + std::to_string(pulse_us) + " us pulse doesn't fit in the PWM period");
  }
  write_file(channel_dir(channel) / "duty_cycle", std::to_string(duty_ns));
}

std::filesystem::path SysfsPwmBoard::channel_dir(int channel) const
{
  return chip_ / ("pwm" + std::to_string(channel));
}

}  // namespace thruster_driver
