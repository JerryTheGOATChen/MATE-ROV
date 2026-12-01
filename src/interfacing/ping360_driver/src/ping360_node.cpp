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

#include "ping360_driver/ping360_node.hpp"

#include <chrono>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "ping360_driver/conversions.hpp"
#include "ping360_driver/fake_ping360.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace ping360_driver
{

namespace
{

constexpr int kWarningThrottleMs = 5000;

}

std::unique_ptr<PingSource> open_fake_ping360()
{
  return std::make_unique<FakePing360>();
}

Ping360Node::Ping360Node(const rclcpp::NodeOptions & options, OpenSource open_source)
: LifecycleNode("ping360_node", options)
, open_source_(std::move(open_source))
{
  declare_parameter<double>("range_m", 10.0);
  declare_parameter<int>("number_of_samples", 1200);
  declare_parameter<double>("speed_of_sound", 1500.0);
  declare_parameter<int>("gain_setting", 0);
  declare_parameter<int>("transmit_frequency_khz", 750);
  declare_parameter<int>("step_grad", 1);
  declare_parameter<double>("rate_hz", 20.0);
  declare_parameter<std::string>("frame_id", "ping360_link");
}

Ping360Node::CallbackReturn Ping360Node::on_configure(const rclcpp_lifecycle::State &)
{
  const double range_m = get_parameter("range_m").as_double();
  const int number_of_samples = get_parameter("number_of_samples").as_int();
  const int64_t gain_setting = get_parameter("gain_setting").as_int();
  const int64_t transmit_frequency_khz = get_parameter("transmit_frequency_khz").as_int();
  const int64_t step_grad = get_parameter("step_grad").as_int();
  speed_of_sound_ = get_parameter("speed_of_sound").as_double();
  rate_hz_ = get_parameter("rate_hz").as_double();
  frame_id_ = get_parameter("frame_id").as_string();

  if (number_of_samples < 1 || number_of_samples > kMaxSamples) {
    RCLCPP_ERROR(get_logger(), "number_of_samples must be 1 to %u", kMaxSamples);
    return CallbackReturn::FAILURE;
  }
  if (gain_setting < 0 || gain_setting > 2) {
    RCLCPP_ERROR(get_logger(), "gain_setting must be 0, 1 or 2");
    return CallbackReturn::FAILURE;
  }
  if (step_grad < 1 || step_grad >= kGradiansPerTurn) {
    RCLCPP_ERROR(get_logger(), "step_grad must be 1 to %u", kGradiansPerTurn - 1);
    return CallbackReturn::FAILURE;
  }
  if (transmit_frequency_khz < 1 || transmit_frequency_khz > UINT16_MAX || rate_hz_ <= 0.0) {
    RCLCPP_ERROR(get_logger(), "transmit_frequency_khz and rate_hz must be positive");
    return CallbackReturn::FAILURE;
  }

  settings_ = Ping360Settings();
  settings_.gain_setting = static_cast<uint8_t>(gain_setting);
  settings_.number_of_samples = static_cast<uint16_t>(number_of_samples);
  settings_.transmit_frequency_khz = static_cast<uint16_t>(transmit_frequency_khz);
  step_grad_ = static_cast<uint16_t>(step_grad);
  try {
    settings_.sample_period_ticks = sample_period_for_range(range_m, settings_.number_of_samples, speed_of_sound_);
  } catch (const std::invalid_argument & e) {
    RCLCPP_ERROR(get_logger(), "Invalid range_m, number_of_samples or speed_of_sound: %s", e.what());
    return CallbackReturn::FAILURE;
  }

  try {
    source_ = open_source_();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Failed to open Ping360: %s", e.what());
    return CallbackReturn::FAILURE;
  }

  pings_pub_ = create_publisher<marine_acoustic_msgs::msg::RawSonarImage>("ping360/pings", 10);
  RCLCPP_INFO(
    get_logger(),
    "Configured Ping360Node with range %.2f m, %u samples, sample period %u ticks, "
    "gain setting %u, transmit frequency %u kHz, step %u gradians, rate %.2f Hz",
    range_m,
    settings_.number_of_samples,
    settings_.sample_period_ticks,
    settings_.gain_setting,
    settings_.transmit_frequency_khz,
    step_grad_,
    rate_hz_);
  return CallbackReturn::SUCCESS;
}

Ping360Node::CallbackReturn Ping360Node::on_activate(const rclcpp_lifecycle::State &)
{
  pings_pub_->on_activate();
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz_), [this]() { ping_once(); });
  RCLCPP_INFO(get_logger(), "Activated Ping360Node");
  return CallbackReturn::SUCCESS;
}

Ping360Node::CallbackReturn Ping360Node::on_deactivate(const rclcpp_lifecycle::State &)
{
  timer_.reset();
  pings_pub_->on_deactivate();
  RCLCPP_INFO(get_logger(), "Deactivated Ping360Node");
  return CallbackReturn::SUCCESS;
}

Ping360Node::CallbackReturn Ping360Node::on_cleanup(const rclcpp_lifecycle::State &)
{
  release_resources();
  RCLCPP_INFO(get_logger(), "Cleaned up Ping360Node");
  return CallbackReturn::SUCCESS;
}

Ping360Node::CallbackReturn Ping360Node::on_shutdown(const rclcpp_lifecycle::State &)
{
  release_resources();
  RCLCPP_INFO(get_logger(), "Shut down Ping360Node");
  return CallbackReturn::SUCCESS;
}

void Ping360Node::ping_once()
{
  const auto stamp = now();
  std::optional<Ping360Ping> reply;
  try {
    reply = source_->ping(settings_);
  } catch (const std::exception & e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarningThrottleMs, "Ping360 ping failed: %s", e.what());
    return;
  }

  settings_.angle_grad = next_angle(settings_.angle_grad, step_grad_);

  if (!reply) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarningThrottleMs, "Ping360 ping returned no data");
    return;
  }

  auto msg = to_raw_sonar_image(*reply, speed_of_sound_);
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id_;
  pings_pub_->publish(msg);
}

void Ping360Node::release_resources()
{
  timer_.reset();
  pings_pub_.reset();
  source_.reset();
}

}  // namespace ping360_driver

RCLCPP_COMPONENTS_REGISTER_NODE(ping360_driver::Ping360Node)
