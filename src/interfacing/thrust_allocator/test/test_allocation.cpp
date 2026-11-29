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

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "thrust_allocator/allocation.hpp"

using Catch::Matchers::WithinAbs;
using thrust_allocator::Allocator;
using thrust_allocator::Thruster;
using thrust_allocator::thrusters_from_arrays;
using thrust_allocator::Wrench;

namespace
{

/// A BlueROV2-style layout: four horizontal thrusters at 45 degrees in the corners and two vertical ones
std::vector<Thruster> vectored_six()
{
  return {
    {{0.15, 0.10, 0.0}, {1.0, -1.0, 0.0}},
    {{0.15, -0.10, 0.0}, {1.0, 1.0, 0.0}},
    {{-0.15, 0.10, 0.0}, {1.0, 1.0, 0.0}},
    {{-0.15, -0.10, 0.0}, {1.0, -1.0, 0.0}},
    {{0.0, 0.11, 0.0}, {0.0, 0.0, 1.0}},
    {{0.0, -0.11, 0.0}, {0.0, 0.0, 1.0}},
  };
}

Wrench wrench(double fx, double fy, double fz, double tx, double ty, double tz)
{
  Wrench w;
  w << fx, fy, fz, tx, ty, tz;
  return w;
}

}  // namespace

TEST_CASE("The allocated forces produce the requested wrench", "[allocation]")
{
  const Allocator allocator(vectored_six(), 50.0, 40.0);
  // Everything this layout can do: all directions but pitch
  const Wrench requested = wrench(10.0, -5.0, 8.0, 0.3, 0.0, 1.5);
  const Eigen::VectorXd forces = allocator.allocate(requested);
  const Wrench produced = allocator.matrix() * forces;
  for (int axis = 0; axis < 6; ++axis) {
    REQUIRE_THAT(produced[axis], WithinAbs(requested[axis], 1e-9));
  }
}

TEST_CASE("Pure surge uses the four horizontal thrusters equally", "[allocation]")
{
  const Allocator allocator(vectored_six(), 50.0, 40.0);
  const Eigen::VectorXd forces = allocator.allocate(wrench(20.0, 0, 0, 0, 0, 0));
  for (int i = 0; i < 4; ++i) {
    REQUIRE_THAT(forces[i], WithinAbs(forces[0], 1e-9));
    REQUIRE(forces[i] > 0.0);
  }
  REQUIRE_THAT(forces[4], WithinAbs(0.0, 1e-9));
  REQUIRE_THAT(forces[5], WithinAbs(0.0, 1e-9));
}

TEST_CASE("Pure yaw pushes diagonal pairs in opposite directions", "[allocation]")
{
  const Allocator allocator(vectored_six(), 50.0, 40.0);
  const Eigen::VectorXd forces = allocator.allocate(wrench(0, 0, 0, 0, 0, 2.0));
  REQUIRE_THAT(forces[0], WithinAbs(-forces[1], 1e-9));
  REQUIRE_THAT(forces[0], WithinAbs(forces[2], 1e-9));
  REQUIRE_THAT(forces[1], WithinAbs(forces[3], 1e-9));
  REQUIRE(std::abs(forces[0]) > 0.0);
}

TEST_CASE("Directions the layout can't push in are dropped", "[allocation]")
{
  const Allocator allocator(vectored_six(), 50.0, 40.0);
  REQUIRE(allocator.rank() == 5);
  const Eigen::VectorXd forces = allocator.allocate(wrench(0, 0, 0, 0, 3.0, 0));  // pitch only
  REQUIRE_THAT(forces.norm(), WithinAbs(0.0, 1e-9));
}

TEST_CASE("Saturation scales every force by the same factor", "[allocation]")
{
  const Allocator allocator(vectored_six(), 50.0, 40.0);
  const Wrench small = wrench(10.0, 0, 10.0, 0, 0, 1.0);
  const Eigen::VectorXd unsaturated = allocator.allocate(small);
  const Eigen::VectorXd saturated = allocator.allocate(small * 100.0);

  // The worst thruster sits exactly at its limit
  double worst = 0.0;
  for (Eigen::Index i = 0; i < saturated.size(); ++i) {
    worst = std::max(worst, std::abs(saturated[i]) / (saturated[i] >= 0.0 ? 50.0 : 40.0));
  }
  REQUIRE_THAT(worst, WithinAbs(1.0, 1e-9));
  // Same direction as the small request
  const double scale = saturated[0] / unsaturated[0];
  for (Eigen::Index i = 0; i < saturated.size(); ++i) {
    REQUIRE_THAT(saturated[i], WithinAbs(unsaturated[i] * scale, 1e-9));
  }
}

TEST_CASE("Invalid layouts are rejected", "[allocation]")
{
  REQUIRE_THROWS_AS(Allocator({}, 50.0, 40.0), std::invalid_argument);
  REQUIRE_THROWS_AS(Allocator({{{0, 0, 0}, {0, 0, 0}}}, 50.0, 40.0), std::invalid_argument);
  REQUIRE_THROWS_AS(Allocator(vectored_six(), 0.0, 40.0), std::invalid_argument);

  std::vector<Thruster> thrusters;
  REQUIRE(thrusters_from_arrays({1, 2}, {1, 2}, thrusters).has_value());
  REQUIRE(thrusters_from_arrays({1, 2, 3}, {1, 2, 3, 4, 5, 6}, thrusters).has_value());
  REQUIRE_FALSE(thrusters_from_arrays({1, 2, 3, 4, 5, 6}, {0, 0, 1, 1, 0, 0}, thrusters).has_value());
  REQUIRE(thrusters.size() == 2);
}

TEST_CASE("A grouped pair always gets one force, and loses what only differing forces could do", "[allocation]")
{
  // The two verticals share a PWM line
  const Allocator allocator(vectored_six(), 50.0, 40.0, {0, 1, 2, 3, 4, 4});
  REQUIRE(allocator.group_count() == 5);
  REQUIRE(allocator.rank() == 4);  // surge, sway, heave, yaw; roll needed the verticals to differ
  REQUIRE_THAT(allocator.reach(2), WithinAbs(1.0, 1e-9));
  REQUIRE_THAT(allocator.reach(3), WithinAbs(0.0, 1e-9));

  const Wrench requested = wrench(10.0, -5.0, 8.0, 0.0, 0.0, 1.5);
  const Eigen::VectorXd forces = allocator.allocate(requested);
  REQUIRE(forces.size() == 6);
  REQUIRE(forces[4] == forces[5]);
  REQUIRE_THAT(forces[4], WithinAbs(4.0, 1e-9));
  const Wrench produced = allocator.matrix() * forces;
  for (int axis = 0; axis < 6; ++axis) {
    REQUIRE_THAT(produced[axis], WithinAbs(requested[axis], 1e-9));
  }

  // Roll alone moves nothing
  REQUIRE_THAT(allocator.allocate(wrench(0, 0, 0, 2.0, 0, 0)).norm(), WithinAbs(0.0, 1e-9));
}

TEST_CASE("Groups need one label per thruster", "[allocation]")
{
  REQUIRE_THROWS_AS(Allocator(vectored_six(), 50.0, 40.0, {0, 1, 2}), std::invalid_argument);
  // Any labels work, as long as equal means grouped
  const Allocator relabelled(vectored_six(), 50.0, 40.0, {7, -1, 3, 9, 42, 42});
  REQUIRE(relabelled.group_count() == 5);
}
