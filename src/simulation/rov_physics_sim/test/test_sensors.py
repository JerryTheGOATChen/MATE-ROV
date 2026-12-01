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
"""Checks on the simulated sensor readings. No Gazebo needed."""

import math

import pytest
from rov_physics_sim import sensors

LEVEL = (0.0, 0.0, 0.0, 1.0)
FLOOR = -5.18


def test_depth_is_height_of_the_sensor():
    assert sensors.depth_z((1.0, 2.0, -2.5), LEVEL) == pytest.approx(-2.5)
    # A sensor 0.1 m below base_link, upside down, reads 0.1 m higher
    flipped = sensors.quat_from_rpy(math.pi, 0.0, 0.0)
    assert sensors.depth_z((0, 0, -2.5), flipped, (0, 0, -0.1)) == pytest.approx(-2.4)


def test_altitude_level_and_tilted():
    assert sensors.altitude((0, 0, -2.0), LEVEL, FLOOR) == pytest.approx(3.18)
    # Pitched 20 degrees, the slanted beam is longer
    q = sensors.quat_from_rpy(0.0, math.radians(20), 0.0)
    assert sensors.altitude((0, 0, -2.0), q, FLOOR) == pytest.approx(
        3.18 / math.cos(math.radians(20))
    )


def test_altitude_out_of_range_or_looking_up():
    assert (
        sensors.altitude((0, 0, FLOOR + 0.1), LEVEL, FLOOR) is None
    )  # under the Ping2's 0.3 m minimum
    assert (
        sensors.altitude((0, 0, -2.0), sensors.quat_from_rpy(math.pi, 0, 0), FLOOR)
        is None
    )


def test_accelerometer_reads_gravity_up_at_rest():
    assert sensors.specific_force(LEVEL, (0, 0, 0)) == pytest.approx((0, 0, 9.81))
    # Rolled 90 degrees left, gravity's reaction shows on +y... of the body, i.e. -y once rolled the other way
    q = sensors.quat_from_rpy(math.pi / 2, 0, 0)
    assert sensors.specific_force(q, (0, 0, 0)) == pytest.approx((0, 9.81, 0), abs=1e-9)


def test_accelerometer_feels_forward_acceleration():
    yawed = sensors.quat_from_rpy(0, 0, math.pi / 2)  # facing +y
    f = sensors.specific_force(yawed, (0, 1.0, 0))
    assert f == pytest.approx((1.0, 0.0, 9.81), abs=1e-9)
