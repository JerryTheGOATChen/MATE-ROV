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

#include "thrust_allocator/allocation.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace thrust_allocator
{

Allocator::Allocator(
  std::vector<Thruster> thrusters, double max_forward_n, double max_reverse_n, const std::vector<int> & groups)
: max_forward_n_(max_forward_n)
, max_reverse_n_(max_reverse_n)
{
  //Garbage Collecting
  if (thrusters.empty()) {
    throw std::invalid_argument("there must be at least one thruster");
  }
  if (max_forward_n <= 0.0 || max_reverse_n <= 0.0) {
    throw std::invalid_argument("thrust limits must be positive");
  }
  
  //Allocation Matrix
  matrix_.resize(6, static_cast<Eigen::Index>(thrusters.size()));
  for (std::size_t i = 0; i < thrusters.size(); ++i) {
    const double length = thrusters[i].direction.norm();
    if (length < 1e-9) {
      throw std::invalid_argument("thruster " + std::to_string(i) + " has a zero direction");
    }
    const Eigen::Vector3d d = thrusters[i].direction / length;
    const Eigen::Vector3d torque = thrusters[i].position.cross(d);
    matrix_.col(static_cast<Eigen::Index>(i)) << d, torque;
  }

  if (!groups.empty() && groups.size() != thrusters.size()) {
    throw std::invalid_argument(
      "thruster groups need one label per thruster: got " + std::to_string(groups.size()) + " for " +
      std::to_string(thrusters.size()) + " thrusters");
  }
  // Number the groups in order
  std::map<int, Eigen::Index> column_of_label;
  group_of_.resize(thrusters.size());
  for (std::size_t i = 0; i < thrusters.size(); ++i) {
    const int label = groups.empty() ? static_cast<int>(i) : groups[i];
    const auto inserted = column_of_label.emplace(label, static_cast<Eigen::Index>(column_of_label.size()));
    group_of_[i] = inserted.first->second;
  }
  // Every thruster in a group pushes with the same force f, so together they make f * (sum of their columns)
  group_matrix_ = Eigen::MatrixXd::Zero(6, static_cast<Eigen::Index>(column_of_label.size()));
  for (std::size_t i = 0; i < thrusters.size(); ++i) {
    group_matrix_.col(group_of_[i]) += matrix_.col(static_cast<Eigen::Index>(i));
  }

  // The complete orthogonal decomposition gives a pseudo-inverse that also works when B isn't full rank
  const Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> decomposition(group_matrix_);
  pseudo_inverse_ = decomposition.pseudoInverse();
  rank_ = static_cast<int>(decomposition.rank());
}

Eigen::VectorXd Allocator::allocate(const Wrench & wrench) const
{
  //Allocating the forces
  const Eigen::VectorXd group_forces = pseudo_inverse_ * wrench;
  Eigen::VectorXd forces(static_cast<Eigen::Index>(group_of_.size()));
  for (std::size_t i = 0; i < group_of_.size(); ++i) {
    forces[static_cast<Eigen::Index>(i)] = group_forces[group_of_[i]];
  }

  // Uniform Scaling, caps at max
  double worst = 0.0;
  for (Eigen::Index i = 0; i < forces.size(); ++i) {
    const double limit = forces[i] >= 0.0 ? max_forward_n_ : max_reverse_n_;
    worst = std::max(worst, std::abs(forces[i]) / limit);
  }
  if (worst > 1.0) {
    forces /= worst;
  }
  return forces;
}

double Allocator::reach(int axis) const
{
  // group_matrix_ * pseudo_inverse_ projects a wrench onto what the layout can make; its diagonal entry for an axis
  // is how much of a unit push along that axis survives
  return (group_matrix_ * pseudo_inverse_)(axis, axis);
}

std::optional<std::string> thrusters_from_arrays(
  const std::vector<double> & positions, const std::vector<double> & directions, std::vector<Thruster> & thrusters)
{
  if (positions.empty() || positions.size() % 3 != 0) {
    return "thruster_positions needs x, y, z for each thruster";
  }
  if (directions.size() != positions.size()) {
    return "thruster_directions needs x, y, z for each thruster in thruster_positions";
  }
  thrusters.clear();
  for (std::size_t i = 0; i < positions.size(); i += 3) {
    thrusters.push_back(
      {Eigen::Vector3d(positions[i], positions[i + 1], positions[i + 2]),
       Eigen::Vector3d(directions[i], directions[i + 1], directions[i + 2])});
  }
  return std::nullopt;
}

}  // namespace thrust_allocator
