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
"""Checks on the MATE Task 2.4 props: sizes from the manual, a valid world, the success test."""

import os
import xml.etree.ElementTree as ET

import pytest
from rov_physics_sim import props, world
from rov_physics_sim.vehicle import Vehicle

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
POOL = os.path.join(PKG, "config", "pool.yaml")
VEHICLE = os.path.join(PKG, "config", "vehicle.yaml")


@pytest.fixture
def pool():
    return world.load(POOL)


def test_bay_within_manual_limits(pool):
    bay = pool["props"]["docking_bay"]
    assert bay["height"] < 0.60  # a team-built bay must be under 60 cm
    assert bay["distance"] <= 8.0  # props are within 8 m of the wall
    # the pipe fits the port with room to spare
    assert props.PIPE_OD < props.PORT_ID


def test_payload_weighs_under_10_n_in_water():
    # Boxes in the SDF: their volume is the plastic the water can't fill
    root = ET.fromstring(props.payload_sdf((0, 0, 0, 0, 0, 0)))
    volume = 0.0
    for col in root.iter("collision"):
        x, y, z = (float(v) for v in col.find("geometry/box/size").text.split())
        volume += x * y * z
    net = (props.PAYLOAD_MASS - 1000.0 * volume) * 9.81
    assert 0.0 < net < 10.0


def test_world_with_props_is_valid(pool):
    v = Vehicle.from_file(VEHICLE)
    pose = world.spawn_pose(pool)
    extra = props.docking_bay_sdf(pool) + props.payload_sdf(props.payload_pose(pose))
    sdf = world.world_sdf(
        pool,
        v.sdf(pose=pose, extra=props.gripper_sdf()),
        extra_models=extra,
        sensors=True,
    )
    w = ET.fromstring(sdf).find("world")
    names = {m.get("name") for m in w.findall("model")}
    assert {"rov", "docking_bay", "cargo_payload"} <= names
    rov = [m for m in w.findall("model") if m.get("name") == "rov"][0]
    assert any(
        p.get("name") == "gz::sim::systems::DetachableJoint"
        for p in rov.findall("plugin")
    )
    assert any(
        p.get("name") == "gz::sim::systems::Sensors" for p in w.findall("plugin")
    )


def test_payload_starts_at_the_gripper(pool):
    pose = world.spawn_pose(pool, -1.0)
    px, py, pz, *_ = props.payload_pose(pose)
    # the U-bolt sits on the grip point under the ROV's front
    yaw = pose[5]
    import math

    gx = pose[0] + math.cos(yaw) * props.GRIPPER[0]
    assert px == pytest.approx(gx)
    assert pz + props.UBOLT[2] == pytest.approx(-1.0 + props.GRIPPER[2])


def test_inserted(pool):
    bay_xy, _ = props.bay_frame(pool)
    top = props.port_top_z(pool)
    tip = (
        top + props.PIPE_TIP[2]
    )  # the bucket resting on the rim puts the tip 25 cm down
    assert props.inserted((bay_xy[0], bay_xy[1], tip), bay_xy, top)
    assert not props.inserted(
        (bay_xy[0] + 0.05, bay_xy[1], tip), bay_xy, top
    )  # beside it
    assert not props.inserted(
        (bay_xy[0], bay_xy[1], top + 0.1), bay_xy, top
    )  # above it
