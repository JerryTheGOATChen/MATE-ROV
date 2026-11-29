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

#include <Eigen/Dense>
#include <optional>
#include <string>
#include <vector>

namespace thrust_allocator
{

/// Body force and torque, [fx, fy, fz, tx, ty, tz], in base_link (x forward, y left, z up).
using Wrench = Eigen::Matrix<double, 6, 1>;

/// Where one thruster sits and which way it pushes, in base_link.
struct Thruster
{
  Eigen::Vector3d position;  // m, from the centre of mass
  Eigen::Vector3d direction;  // the way a positive force pushes the ROV; any length, normalised on use
};

/**
 * @brief Splits a body wrench into one force per thruster.
 *
 * Column i of the 6xN allocation matrix B is [d_i; r_i x d_i]. Thrusters in one group share a force, so their columns
 * are summed into a 6xG matrix G, and the forces are f = pinv(G) * wrench: the closest wrench the layout can make,
 * with the smallest forces. If a force is over its limit, all forces are scaled down together, keeping the direction.
 */
class Allocator
{
public:
  /// `groups` has a label per thruster; equal labels get equal forces. Empty means every thruster is on its own.
  /// @throws std::invalid_argument for no thrusters, a zero direction, non-positive limits, or a wrong-sized `groups`
  Allocator(
    std::vector<Thruster> thrusters, double max_forward_n, double max_reverse_n, const std::vector<int> & groups = {});

  /// One force in N per thruster, in the order the thrusters were given.
  Eigen::VectorXd allocate(const Wrench & wrench) const;

  /// The 6xN allocation matrix B.
  const Eigen::MatrixXd & matrix() const
  {
    return matrix_;
  }

  /// How many of the 6 wrench directions the layout can push in.
  int rank() const
  {
    return rank_;
  }

  /// Number of groups, G.
  int group_count() const
  {
    return static_cast<int>(group_matrix_.cols());
  }

  /// How much of a push along `axis` (0-5: fx, fy, fz, tx, ty, tz) the layout can make, from 0 (none) to 1 (all).
  double reach(int axis) const;

private:
  Eigen::MatrixXd matrix_;
  Eigen::MatrixXd group_matrix_;  // G
  Eigen::MatrixXd pseudo_inverse_;  // pinv(G)
  std::vector<Eigen::Index> group_of_;  // group of each thruster
  double max_forward_n_;
  double max_reverse_n_;
  int rank_{0};
};

/// Builds thrusters from the node's flat [x, y, z, x, y, z, ...] parameter arrays.
/// @returns why the arrays can't be used, or nothing on success
std::optional<std::string> thrusters_from_arrays(
  const std::vector<double> & positions, const std::vector<double> & directions, std::vector<Thruster> & thrusters);

}  // namespace thrust_allocator
