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

#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

namespace thrust_allocator
{

/// Body force and torque, [fx, fy, fz, tx, ty, tz], in base_link (x forward, y left, z up).
using Wrench = Eigen::Matrix<double, 6, 1>;

/// Where one thruster sits and which way it pushes, in base_link.
struct Thruster
{
  Eigen::Vector3d position;   // m, from the centre of mass
  Eigen::Vector3d direction;  // the way a positive force pushes the ROV; any length, normalised on use
};

/**
 * @brief Splits a body wrench into one force per thruster.
 *
 * Column i of the 6xN allocation matrix B is the wrench thruster i makes per newton: [d_i; r_i x d_i]. The forces are
 * the least-squares solution f = pinv(B) * wrench. Directions the layout can't push in (rank of B below 6) are
 * dropped. If any force is beyond its thruster's limit, every force is scaled down by the same factor, so the ROV
 * pushes in the requested direction, just weaker.
 *
 * Thrusters in one group always get the same force, e.g. two thrusters wired to one PWM line. A group acts like one
 * thruster whose column is the sum of its members' columns, so the solve runs on a 6xG matrix with one column per
 * group, and each member gets its group's force. Whatever the group can't do on its own (a vertical pair can't
 * roll) is dropped like any other unreachable direction.
 */
class Allocator
{
public:
  /// `groups` holds a label per thruster; thrusters with the same label get the same force. Empty means every
  /// thruster is on its own.
  /// @throws std::invalid_argument for no thrusters, a zero direction, non-positive limits, or a `groups` that
  /// isn't empty and doesn't have one label per thruster
  Allocator(
    std::vector<Thruster> thrusters, double max_forward_n, double max_reverse_n, const std::vector<int> & groups = {});

  /// One force in N per thruster, in the order the thrusters were given.
  Eigen::VectorXd allocate(const Wrench & wrench) const;

  /// The 6xN allocation matrix, one column per thruster.
  const Eigen::MatrixXd & matrix() const {return matrix_;}

  /// How many of the 6 wrench directions this layout can push in, with the groups taken into account.
  int rank() const {return rank_;}

  /// How many independent forces the solve has: one per group.
  int group_count() const {return static_cast<int>(group_matrix_.cols());}

  /// How much of a pure push along `axis` (0-5: fx, fy, fz, tx, ty, tz) the layout can make: 1 for all of it, 0 for
  /// none. Between the two, a request along that axis also comes out partly along others.
  double reach(int axis) const;

private:
  Eigen::MatrixXd matrix_;
  Eigen::MatrixXd group_matrix_;  // 6xG, column g = sum of the columns of group g's thrusters
  Eigen::MatrixXd pseudo_inverse_;  // of group_matrix_, G x 6
  std::vector<Eigen::Index> group_of_;  // the column of group_matrix_ each thruster belongs to
  double max_forward_n_;
  double max_reverse_n_;
  int rank_{0};
};

/// Builds thrusters from flat [x, y, z, x, y, z, ...] arrays, as the node's parameters hold them.
/// @returns why the arrays can't be used, or nothing if `thrusters` was filled in
std::optional<std::string> thrusters_from_arrays(
  const std::vector<double> & positions, const std::vector<double> & directions, std::vector<Thruster> & thrusters);

}  // namespace thrust_allocator
