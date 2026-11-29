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

#include "thruster_driver/thruster_driver_node.hpp"

#include <chrono>
#include <cstdint>
#include <exception>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"

namespace thruster_driver
{
namespace
{

constexpr int kErrorThrottleMs = 2000;
constexpr int kPulseLogThrottleMs = 1000;

ThrusterDriverNode::Clock::duration seconds(double s)
{
  return std::chrono::duration_cast<ThrusterDriverNode::Clock::duration>(std::chrono::duration<double>(s));
}

std::vector<int> to_ints(const std::vector<int64_t> & values)
{
  return std::vector<int>(values.begin(), values.end());
}

std::string join(const std::vector<double> & values)
{
  std::ostringstream out;
  for (std::size_t i = 0; i < values.size(); ++i) {
    out << (i == 0 ? "" : " ") << values[i];
  }
  return out.str();
}

}  // namespace

std::unique_ptr<PwmBoard> open_board(const BoardSettings & settings)
{
  if (settings.backend == "fake") {
    return std::make_unique<FakePwmBoard>();
  }
  if (settings.backend == "sysfs") {
    return std::make_unique<SysfsPwmBoard>(settings.pwm_chip, settings.channels, settings.frequency_hz);
  }
  throw std::invalid_argument("unknown backend '" + settings.backend + "', expected 'fake' or 'sysfs'");
}

ThrusterDriverNode::ThrusterDriverNode(const rclcpp::NodeOptions & options, OpenBoard open)
: LifecycleNode("thruster_driver_node", options)
, open_(std::move(open))
{
  // Defaults: six Z80E-290s at 12 V; the YAML has the full thrust curve
  declare_parameter<std::vector<int64_t>>("channels", {0, 1, 2, 3, 4, 5});
  declare_parameter<std::vector<bool>>("reversed", {false, false, false, false, false, false});
  declare_parameter<std::vector<double>>("curve_force_n", {-31.4, -0.1, 0.0, 0.1, 35.3});
  declare_parameter<std::vector<double>>("curve_pulse_us", {1100.0, 1460.0, 1500.0, 1540.0, 1900.0});
  declare_parameter<double>("neutral_us", 1500.0);
  declare_parameter<double>("min_us", 1100.0);
  declare_parameter<double>("max_us", 1900.0);
  declare_parameter<double>("rate_hz", 50.0);
  declare_parameter<double>("arm_time_s", 3.0);
  declare_parameter<double>("cmd_timeout_s", 0.5);
  declare_parameter<double>("estop_timeout_s", 0.3);
  declare_parameter<std::string>("backend", "fake");
  declare_parameter<double>("pwm_frequency_hz", 50.0);
  declare_parameter<std::string>("pwm_chip", "/sys/class/pwm/pwmchip0");
}

ThrusterDriverNode::~ThrusterDriverNode()
{
  // Last chance: the board keeps its last pulse widths after we're gone
  write_neutral();
}

ThrusterDriverNode::CallbackReturn ThrusterDriverNode::on_configure(const rclcpp_lifecycle::State &)
{
  config_.channels = to_ints(get_parameter("channels").as_integer_array());
  config_.reversed = get_parameter("reversed").as_bool_array();
  config_.curve.force_n = get_parameter("curve_force_n").as_double_array();
  config_.curve.pulse_us = get_parameter("curve_pulse_us").as_double_array();
  config_.neutral_us = get_parameter("neutral_us").as_double();
  config_.min_us = get_parameter("min_us").as_double();
  config_.max_us = get_parameter("max_us").as_double();
  rate_hz_ = get_parameter("rate_hz").as_double();
  const double arm_time_s = get_parameter("arm_time_s").as_double();
  const double cmd_timeout_s = get_parameter("cmd_timeout_s").as_double();
  const double estop_timeout_s = get_parameter("estop_timeout_s").as_double();

  BoardSettings settings;
  settings.backend = get_parameter("backend").as_string();
  settings.frequency_hz = get_parameter("pwm_frequency_hz").as_double();
  settings.pwm_chip = get_parameter("pwm_chip").as_string();
  settings.channels = config_.channels;
  log_pulses_ = settings.backend == "fake";

  if (const auto problem = validate(config_)) {
    RCLCPP_ERROR(get_logger(), "Invalid thruster config: %s", problem->c_str());
    return CallbackReturn::FAILURE;
  }
  if (rate_hz_ <= 0.0 || arm_time_s < 0.0 || cmd_timeout_s <= 0.0 || estop_timeout_s <= 0.0) {
    RCLCPP_ERROR(get_logger(), "rate_hz and the timeouts must be positive, and arm_time_s not negative");
    return CallbackReturn::FAILURE;
  }
  arm_time_ = seconds(arm_time_s);
  cmd_timeout_ = seconds(cmd_timeout_s);
  estop_timeout_ = seconds(estop_timeout_s);

  try {
    board_ = open_(settings);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Could not open the '%s' PWM board: %s", settings.backend.c_str(), e.what());
    return CallbackReturn::FAILURE;
  }
  // Neutral from the start, so the ESCs begin arming as soon as the board is up
  write_neutral();

  forces_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
    "thrusters/forces", rclcpp::QoS(1), [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
      forces_ = msg->data;
      forces_time_ = Clock::now();
    });
  estop_sub_ = create_subscription<std_msgs::msg::Bool>(
    "pilot/estop", rclcpp::QoS(1).reliable(), [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
      estop_ = msg->data;
      estop_time_ = Clock::now();
    });
  pulses_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("thrusters/pulses_us", rclcpp::QoS(1));

  RCLCPP_INFO(
    get_logger(), "Configured %zu thrusters on the '%s' backend", config_.channels.size(), settings.backend.c_str());
  return CallbackReturn::SUCCESS;
}

ThrusterDriverNode::CallbackReturn ThrusterDriverNode::on_activate(const rclcpp_lifecycle::State &)
{
  // Forces from before activating are stale by definition
  forces_.clear();
  forces_time_.reset();
  activated_at_ = Clock::now();
  last_stop_reason_.clear();
  pulses_pub_->on_activate();
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz_), [this]() { on_timer(); });
  return CallbackReturn::SUCCESS;
}

ThrusterDriverNode::CallbackReturn ThrusterDriverNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  timer_.reset();
  write_neutral();
  // Tell the sim the thrusters stopped too, before going quiet
  publish_pulses(std::vector<double>(config_.channels.size(), config_.neutral_us));
  pulses_pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

ThrusterDriverNode::CallbackReturn ThrusterDriverNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  release_resources();
  return CallbackReturn::SUCCESS;
}

ThrusterDriverNode::CallbackReturn ThrusterDriverNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  release_resources();
  return CallbackReturn::SUCCESS;
}

ThrusterDriverNode::CallbackReturn ThrusterDriverNode::on_error(const rclcpp_lifecycle::State &)
{
  release_resources();
  // Back to unconfigured, so the lifecycle manager can try again
  return CallbackReturn::SUCCESS;
}

std::optional<std::string> ThrusterDriverNode::stop_reason(Clock::time_point now) const
{
  if (now - activated_at_ < arm_time_) {
    return "arming the ESCs";
  }
  if (!estop_time_) {
    return "no e-stop heartbeat yet";
  }
  if (now - *estop_time_ > estop_timeout_) {
    return "the e-stop heartbeat stopped";
  }
  if (estop_) {
    return "e-stop";
  }
  if (!forces_time_) {
    return "no forces yet";
  }
  if (now - *forces_time_ > cmd_timeout_) {
    return "the forces stopped";
  }
  if (forces_.size() != config_.channels.size()) {
    return "got " + std::to_string(forces_.size()) + " forces for " + std::to_string(config_.channels.size()) +
           " thrusters";
  }
  if (auto conflict = shared_channel_conflict(config_, forces_)) {
    return conflict;
  }
  return std::nullopt;
}

void ThrusterDriverNode::on_timer()
{
  const auto reason = stop_reason(Clock::now());
  // Log changes only, or a 50 Hz loop would flood the log
  const std::string reason_text = reason.value_or("");
  if (reason_text != last_stop_reason_) {
    if (reason) {
      RCLCPP_INFO(get_logger(), "Thrusters at neutral: %s", reason->c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Thrusters following the forces");
    }
    last_stop_reason_ = reason_text;
  }

  const auto pulses = pulses_for(config_, forces_, reason.has_value());
  write_pulses(pulses);
  publish_pulses(pulses);
  if (log_pulses_) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), kPulseLogThrottleMs, "Pulses (us): %s", join(pulses).c_str());
  }
}

void ThrusterDriverNode::write_pulses(const std::vector<double> & pulses)
{
  if (!board_) {
    return;
  }
  for (std::size_t i = 0; i < pulses.size(); ++i) {
    try {
      board_->set_pulse_us(config_.channels[i], pulses[i]);
    } catch (const std::exception & e) {
      // Keep going: the other channels may still reach their ESCs
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), kErrorThrottleMs, "Could not set channel %d: %s", config_.channels[i], e.what());
    }
  }
}

void ThrusterDriverNode::publish_pulses(const std::vector<double> & pulses)
{
  if (!pulses_pub_ || !pulses_pub_->is_activated()) {
    return;
  }
  std_msgs::msg::Float64MultiArray msg;
  msg.data = pulses;
  pulses_pub_->publish(msg);
}

void ThrusterDriverNode::write_neutral()
{
  write_pulses(std::vector<double>(config_.channels.size(), config_.neutral_us));
}

void ThrusterDriverNode::release_resources()
{
  timer_.reset();
  write_neutral();
  forces_sub_.reset();
  estop_sub_.reset();
  pulses_pub_.reset();
  board_.reset();
}

}  // namespace thruster_driver

RCLCPP_COMPONENTS_REGISTER_NODE(thruster_driver::ThrusterDriverNode)
