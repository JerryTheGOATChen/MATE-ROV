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

#include <functional>
#include <memory>
#include <string>

#include "marine_acoustic_msgs/msg/raw_sonar_image.hpp"
#include "ping360_driver/ping360_types.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace ping360_driver
{

std::unique_ptr<PingSource> open_fake_ping360();

class Ping360Node : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using OpenSource = std::function<std::unique_ptr<PingSource>()>;

  explicit Ping360Node(const rclcpp::NodeOptions & options, OpenSource open_source = open_fake_ping360);

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  void ping_once();
  void release_resources();

  OpenSource open_source_;

  Ping360Settings settings_;
  double speed_of_sound_{1500.0};
  uint16_t step_grad_{1};
  double rate_hz_{20.0};
  std::string frame_id_;

  std::unique_ptr<PingSource> source_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp_lifecycle::LifecyclePublisher<marine_acoustic_msgs::msg::RawSonarImage>::SharedPtr pings_pub_;
};

}  // namespace ping360_driver
