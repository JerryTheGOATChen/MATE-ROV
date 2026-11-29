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

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "thruster_driver/pwm_board.hpp"
#include "thruster_driver/pwm_math.hpp"

namespace thruster_driver
{

/// Which PWM hardware to open, from the node's parameters.
struct BoardSettings
{
  std::string backend;  // "fake" or "sysfs"
  std::vector<int> channels;  // the channels the thrusters use
  std::string pwm_chip;  // sysfs only, e.g. /sys/class/pwm/pwmchip0
  double frequency_hz{50.0};
};

/// Opens the board `settings` names.
/// @throws std::invalid_argument for an unknown backend, or whatever the board's constructor throws
std::unique_ptr<PwmBoard> open_board(const BoardSettings & settings);

/**
 * @brief Turns per-thruster forces into ESC pulse widths, holding every thruster at neutral whenever it isn't sure.
 *
 * Every `rate_hz` while active, each thruster gets the pulse for its latest force, or neutral while the ESCs arm, on
 * e-stop, when `pilot/estop` or `thrusters/forces` is missing or stale, when the forces message is malformed, or when
 * thrusters sharing a channel disagree. Every lifecycle exit writes neutral first. Message ages use the steady clock,
 * so a system clock jump can't hide a silent topic. Parameters are described in config/thruster_driver.yaml.
 *
 * Subscribes: `thrusters/forces` (std_msgs/Float64MultiArray, N per thruster), `pilot/estop` (std_msgs/Bool
 * heartbeat, true means stop)
 * Publishes: `thrusters/pulses_us` (std_msgs/Float64MultiArray, us per thruster in thruster order), for the sim and
 * debugging
 */
class ThrusterDriverNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using OpenBoard = std::function<std::unique_ptr<PwmBoard>(const BoardSettings & settings)>;
  using Clock = std::chrono::steady_clock;

  /// `open` opens the board at configure; tests can pass one that returns a fake.
  explicit ThrusterDriverNode(const rclcpp::NodeOptions & options, OpenBoard open = open_board);
  ~ThrusterDriverNode() override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

private:
  void on_timer();
  /// Why the thrusters must stop right now, or nothing if they may follow the forces.
  std::optional<std::string> stop_reason(Clock::time_point now) const;
  void write_pulses(const std::vector<double> & pulses);
  void write_neutral();
  void publish_pulses(const std::vector<double> & pulses);
  void release_resources();

  OpenBoard open_;

  // Parameters
  ThrusterConfig config_;
  double rate_hz_{50.0};
  Clock::duration arm_time_{};
  Clock::duration cmd_timeout_{};
  Clock::duration estop_timeout_{};
  bool log_pulses_{false};

  std::unique_ptr<PwmBoard> board_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr forces_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr pulses_pub_;

  // Latest inputs. An empty time means never received.
  std::vector<double> forces_;
  std::optional<Clock::time_point> forces_time_;
  bool estop_{true};
  std::optional<Clock::time_point> estop_time_;
  Clock::time_point activated_at_{};
  std::string last_stop_reason_;
};

}  // namespace thruster_driver
