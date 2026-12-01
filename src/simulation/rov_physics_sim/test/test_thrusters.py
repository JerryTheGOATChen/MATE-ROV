# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Checks on the sim's thrusters, built from the allocator's thrusters.yaml. No Gazebo needed."""

import math
import os
import xml.etree.ElementTree as ET

import pytest
from rov_physics_sim import thrusters as thr
from rov_physics_sim import world
from rov_physics_sim.vehicle import Vehicle

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VEHICLE = os.path.join(PKG, "config", "vehicle.yaml")
POOL = os.path.join(PKG, "config", "pool.yaml")
THRUSTERS = os.path.join(
    PKG, "..", "..", "action", "rov_thrust_allocator", "config", "thrusters.yaml"
)
JERRY_ALLOCATOR = os.path.join(
    PKG,
    "..",
    "..",
    "interfacing",
    "thrust_allocator",
    "config",
    "thrust_allocator.yaml",
)
JERRY_DRIVER = os.path.join(
    PKG, "..", "..", "interfacing", "thruster_driver", "config", "thruster_driver.yaml"
)


def test_loads_jerrys_layout_and_curve():
    ts = thr.load(JERRY_ALLOCATOR, JERRY_DRIVER)
    assert len(ts) == 6
    assert ts[0].position == pytest.approx((0.2395, 0.2392, 0.0))
    assert ts[0].direction == pytest.approx((math.sqrt(0.5), -math.sqrt(0.5), 0.0))
    assert ts[4].direction == pytest.approx((0.0, 0.0, 1.0))
    t = ts[0]
    # The driver's curve, inverted: its end points and neutral
    assert t.force_from_pulse(1500) == pytest.approx(0.0)
    assert t.force_from_pulse(1900) == pytest.approx(35.3)
    assert t.force_from_pulse(1100) == pytest.approx(-31.4)
    assert t.force_from_pulse(1795) == pytest.approx(17.65)
    assert t.force_from_pulse(1520) == pytest.approx(0.05)  # inside the deadband
    t.reversed = True
    assert t.force_from_pulse(1900) == pytest.approx(-35.3)


@pytest.fixture
def thrusters():
    # Kenley's rov_thrust_allocator isn't on main yet; these checks run once it lands.
    if not os.path.exists(THRUSTERS):
        pytest.skip("rov_thrust_allocator's thrusters.yaml isn't in this checkout")
    return thr.load(THRUSTERS)


def test_loads_kenleys_six(thrusters):
    assert [t.name for t in thrusters] == [
        "T1_front_left",
        "T2_front_right",
        "T3_rear_left",
        "T4_rear_right",
        "T5_vert_left",
        "T6_vert_right",
    ]
    for t in thrusters:
        assert math.isclose(math.hypot(*t.direction), 1.0)
        assert t.max_forward > 0 and t.max_reverse > 0


def test_pwm_to_force_matches_allocator_map(thrusters):
    t = thrusters[0]
    assert t.force_from_pulse(1500) == 0.0
    assert t.force_from_pulse(1900) == pytest.approx(t.max_forward)
    assert t.force_from_pulse(1100) == pytest.approx(-t.max_reverse)
    assert t.force_from_pulse(1700) == pytest.approx(t.max_forward / 2)
    assert t.force_from_pulse(2100) == pytest.approx(t.max_forward)  # clamped


def test_model_gets_a_thruster_system_per_thruster(thrusters):
    vehicle = Vehicle.from_file(VEHICLE)
    pool = world.load(POOL)
    sdf = world.world_sdf(
        pool, vehicle.sdf(pose=world.spawn_pose(pool), thrusters=thrusters), "no_wall"
    )
    model = [m for m in ET.fromstring(sdf).iter("model") if m.get("name") == "rov"][0]
    joints = {j.get("name"): j for j in model.findall("joint")}
    systems = [
        p
        for p in model.findall("plugin")
        if p.get("name") == "gz::sim::systems::Thruster"
    ]
    assert len(systems) == len(thrusters)
    for t in thrusters:
        axis = [float(x) for x in joints[t.joint].find("axis/xyz").text.split()]
        assert axis == pytest.approx(list(t.direction), abs=1e-5)
    # Propeller links have no collision, so they add no buoyancy and change no trim
    for link in model.findall("link"):
        if link.get("name") != "base_link":
            assert link.find("collision") is None


def test_positions_are_from_the_centre_of_gravity(thrusters):
    com = (0.0, 0.0, -0.03)
    assert thr.in_base_link(thrusters[4], com) == pytest.approx((0.0, 0.18, -0.03))


def test_bridge_entries(thrusters):
    entries = thr.bridge_entries(thrusters)
    assert len(entries) == 6
    assert (
        entries[0]["gz_topic_name"] == "/model/rov/joint/T1_front_left_joint/cmd_thrust"
    )
    assert all(e["direction"] == "ROS_TO_GZ" for e in entries)
