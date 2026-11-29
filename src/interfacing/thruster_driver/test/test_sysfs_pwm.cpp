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

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "thruster_driver/pwm_board.hpp"

namespace fs = std::filesystem;
using thruster_driver::SysfsPwmBoard;

namespace
{

/// A folder laid out like /sys/class/pwm/pwmchip0 after its channels were exported. Real sysfs makes the pwm<N>
/// folders itself on export; plain files can't, so they exist from the start.
class FakeChip
{
public:
  explicit FakeChip(int channels)
  : root_(fs::temp_directory_path() / ("fake_pwmchip_" + std::to_string(::getpid())))
  {
    fs::remove_all(root_);
    fs::create_directories(root_);
    write(root_ / "npwm", std::to_string(channels));
    write(root_ / "export", "");
    for (int i = 0; i < channels; ++i) {
      const auto dir = root_ / ("pwm" + std::to_string(i));
      fs::create_directories(dir);
      // As if an earlier run crashed mid-thrust
      write(dir / "period", "20000000");
      write(dir / "duty_cycle", "1900000");
      write(dir / "enable", "1");
    }
  }

  ~FakeChip()
  {
    fs::remove_all(root_);
  }

  const fs::path & path() const
  {
    return root_;
  }

  std::string read(int channel, const std::string & file) const
  {
    std::ifstream in(root_ / ("pwm" + std::to_string(channel)) / file);
    std::string value;
    in >> value;
    return value;
  }

private:
  static void write(const fs::path & path, const std::string & value)
  {
    std::ofstream(path) << value;
  }

  fs::path root_;
};

}  // namespace

TEST_CASE("Opening sets the period and stops pulses left over from an earlier run", "[sysfs_pwm]")
{
  const FakeChip chip(4);
  const SysfsPwmBoard board(chip.path(), {0, 1, 2, 3}, 50.0);
  for (int channel = 0; channel < 4; ++channel) {
    REQUIRE(chip.read(channel, "period") == "20000000");
    REQUIRE(chip.read(channel, "duty_cycle") == "0");
    REQUIRE(chip.read(channel, "enable") == "1");
  }
}

TEST_CASE("A pulse width becomes a duty cycle in nanoseconds", "[sysfs_pwm]")
{
  const FakeChip chip(4);
  SysfsPwmBoard board(chip.path(), {0, 2}, 50.0);
  board.set_pulse_us(2, 1500.0);
  REQUIRE(chip.read(2, "duty_cycle") == "1500000");
  board.set_pulse_us(2, 1698.1);
  REQUIRE(chip.read(2, "duty_cycle") == "1698100");
  // A shorter number must replace the old one, not overwrite its start
  board.set_pulse_us(2, 0.0);
  REQUIRE(chip.read(2, "duty_cycle") == "0");
  REQUIRE(chip.read(1, "duty_cycle") == "1900000");  // never set up, so untouched
}

TEST_CASE("Thrusters sharing a channel set it up once", "[sysfs_pwm]")
{
  const FakeChip chip(4);
  SysfsPwmBoard board(chip.path(), {0, 1, 3, 3}, 50.0);
  board.set_pulse_us(3, 1600.0);
  REQUIRE(chip.read(3, "duty_cycle") == "1600000");
}

TEST_CASE("Bad channels, pulses and chips are rejected", "[sysfs_pwm]")
{
  const FakeChip chip(4);
  REQUIRE_THROWS_AS(SysfsPwmBoard(chip.path(), {0, 4}, 50.0), std::invalid_argument);
  REQUIRE_THROWS_AS(SysfsPwmBoard(chip.path(), {0}, 0.0), std::invalid_argument);
  REQUIRE_THROWS_AS(SysfsPwmBoard(chip.path() / "missing", {0}, 50.0), std::system_error);

  SysfsPwmBoard board(chip.path(), {0}, 50.0);
  REQUIRE_THROWS_AS(board.set_pulse_us(1, 1500.0), std::invalid_argument);  // not set up
  REQUIRE_THROWS_AS(board.set_pulse_us(0, 25000.0), std::invalid_argument);  // longer than 20 ms
}
