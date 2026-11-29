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
 * Publishes once per wrench received; it has no timer of its own. When wrenches stop, forces stop, and
 * thruster_driver's timeout takes the thrusters to neutral.
 *
 * Parameters:
 *  - `thruster_positions` (double[]): x, y, z in m per thruster, from the centre of mass, in base_link
 *  - `thruster_directions` (double[]): x, y, z per thruster, the way a positive force pushes the ROV
 *  - `thruster_groups` (int[]): a label per thruster; thrusters with the same label always get the same force, for
 *    thrusters that share a PWM line. Empty (the default) means every thruster is on its own
 *  - `max_forward_n`, `max_reverse_n` (double): the most each thruster can push either way
 *  - `frame_id` (string): the frame wrenches must be in; others are dropped with a warning
 *
 * Subscribes:
 *  - `controls/wrench` (geometry_msgs/WrenchStamped)
 *
 * Publishes:
 *  - `thrusters/forces` (std_msgs/Float64MultiArray): force in N per thruster, in parameter order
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
