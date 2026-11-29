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

#include "thrust_allocator/thrust_allocator_node.hpp"

#include <cstdint>
#include <exception>
#include <string>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"

namespace thrust_allocator
{
namespace
{

constexpr int kWarningThrottleMs = 5000;
const char * const kAxisNames[6] = {"surge (fx)", "sway (fy)", "heave (fz)", "roll (tx)", "pitch (ty)", "yaw (tz)"};

}  // namespace

ThrustAllocatorNode::ThrustAllocatorNode(const rclcpp::NodeOptions & options)
: LifecycleNode("thrust_allocator_node", options)
{
  // No default layout: a wrong one would push the ROV the wrong way, so configuring fails until it's set
  declare_parameter<std::vector<double>>("thruster_positions", std::vector<double>{});
  declare_parameter<std::vector<double>>("thruster_directions", std::vector<double>{});
  declare_parameter<std::vector<int64_t>>("thruster_groups", std::vector<int64_t>{});
  declare_parameter<double>("max_forward_n", 35.3);
  declare_parameter<double>("max_reverse_n", 31.4);
  declare_parameter<std::string>("frame_id", "base_link");
}

ThrustAllocatorNode::CallbackReturn ThrustAllocatorNode::on_configure(const rclcpp_lifecycle::State &)
{
  const auto positions = get_parameter("thruster_positions").as_double_array();
  const auto directions = get_parameter("thruster_directions").as_double_array();
  const auto group_labels = get_parameter("thruster_groups").as_integer_array();
  const std::vector<int> groups(group_labels.begin(), group_labels.end());
  const double max_forward_n = get_parameter("max_forward_n").as_double();
  const double max_reverse_n = get_parameter("max_reverse_n").as_double();
  frame_id_ = get_parameter("frame_id").as_string();

  std::vector<Thruster> thrusters;
  if (const auto problem = thrusters_from_arrays(positions, directions, thrusters)) {
    RCLCPP_ERROR(get_logger(), "Invalid thruster layout: %s", problem->c_str());
    return CallbackReturn::FAILURE;
  }
  try {
    allocator_.emplace(thrusters, max_forward_n, max_reverse_n, groups);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Invalid thruster layout: %s", e.what());
    return CallbackReturn::FAILURE;
  }

  // Say which directions the layout can't push in, so nobody tunes a controller for them
  if (allocator_->rank() < 6) {
    for (int axis = 0; axis < 6; ++axis) {
      const double reach = allocator_->reach(axis);
      if (reach < 1e-6) {
        RCLCPP_WARN(get_logger(), "The thrusters can't push in %s; requests for it are ignored", kAxisNames[axis]);
      } else if (reach < 1.0 - 1e-6) {
        RCLCPP_WARN(
          get_logger(),
          "The thrusters can only partly push in %s (%.0f%%); requests for it leak into other directions",
          kAxisNames[axis],
          100.0 * reach);
      }
    }
    RCLCPP_WARN(get_logger(), "The layout controls %d of 6 directions", allocator_->rank());
  }

  forces_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("thrusters/forces", rclcpp::QoS(1));
  wrench_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
    "controls/wrench", rclcpp::QoS(1), [this](geometry_msgs::msg::WrenchStamped::ConstSharedPtr msg) {
      on_wrench(*msg);
    });

  RCLCPP_INFO(get_logger(), "Configured %zu thrusters in %d groups", thrusters.size(), allocator_->group_count());
  return CallbackReturn::SUCCESS;
}

ThrustAllocatorNode::CallbackReturn ThrustAllocatorNode::on_activate(const rclcpp_lifecycle::State &)
{
  forces_pub_->on_activate();
  return CallbackReturn::SUCCESS;
}

ThrustAllocatorNode::CallbackReturn ThrustAllocatorNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  forces_pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

ThrustAllocatorNode::CallbackReturn ThrustAllocatorNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  release_resources();
  return CallbackReturn::SUCCESS;
}

ThrustAllocatorNode::CallbackReturn ThrustAllocatorNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  release_resources();
  return CallbackReturn::SUCCESS;
}

void ThrustAllocatorNode::on_wrench(const geometry_msgs::msg::WrenchStamped & msg)
{
  if (!forces_pub_->is_activated()) {
    return;
  }
  // An empty frame is accepted, so `ros2 topic pub` works without filling in the header
  if (!msg.header.frame_id.empty() && msg.header.frame_id != frame_id_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      kWarningThrottleMs,
      "Dropping a wrench in '%s'; expected '%s'",
      msg.header.frame_id.c_str(),
      frame_id_.c_str());
    return;
  }

  Wrench wrench;
  wrench << msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z, msg.wrench.torque.x, msg.wrench.torque.y,
    msg.wrench.torque.z;
  if (!wrench.allFinite()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarningThrottleMs, "Dropping a wrench with NaN or inf");
    return;
  }

  const Eigen::VectorXd forces = allocator_->allocate(wrench);
  std_msgs::msg::Float64MultiArray out;
  out.data.assign(forces.data(), forces.data() + forces.size());
  forces_pub_->publish(out);
}

void ThrustAllocatorNode::release_resources()
{
  wrench_sub_.reset();
  forces_pub_.reset();
  allocator_.reset();
}

}  // namespace thrust_allocator

RCLCPP_COMPONENTS_REGISTER_NODE(thrust_allocator::ThrustAllocatorNode)
