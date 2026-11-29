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

#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "thrust_allocator/allocation.hpp"

namespace thrust_allocator
{

/**
 * @brief Turns the body wrench the velocity controller asks for into one force per thruster.
 *
 * ROS2 Wrapper for logic
 * Publishes once per wrench received, with no timer of its own: when wrenches stop, forces stop, and
 * thruster_driver's timeout takes the thrusters to neutral. Parameters are described in config/thrust_allocator.yaml.
 *
 * Subscribes: `controls/wrench` (geometry_msgs/WrenchStamped)
 * Publishes: `thrusters/forces` (std_msgs/Float64MultiArray), N per thruster, in parameter order
 */
class ThrustAllocatorNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit ThrustAllocatorNode(const rclcpp::NodeOptions & options);

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  void on_wrench(const geometry_msgs::msg::WrenchStamped & msg);
  void release_resources();

  std::string frame_id_;
  std::optional<Allocator> allocator_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_sub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr forces_pub_;
};

}  // namespace thrust_allocator
