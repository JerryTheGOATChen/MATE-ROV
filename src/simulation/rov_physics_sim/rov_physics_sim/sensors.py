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
"""What the ROV's sensors would read, from its true pose and motion.

Plain Python with no ROS imports, so it can be unit tested. sensor_sim wraps it in a node that
publishes on the real drivers' topics.

Conventions: world is z up with the water surface at z = 0; base_link is x forward, y left, z up;
quaternions are (x, y, z, w) and rotate base_link into world.
"""

import math

GRAVITY = 9.81

# Ping2: 25 degree beam, ranges from 0.3 m (blue robotics spec) to well past the pool's depth.
PING2_MIN_RANGE = 0.3
PING2_MAX_RANGE = 50.0
PING2_FIELD_OF_VIEW = 0.436


def rotate(q, v):
    """v rotated by unit quaternion q."""
    x, y, z, w = q
    # t = 2 * cross(q.xyz, v); v' = v + w t + cross(q.xyz, t)
    tx = 2 * (y * v[2] - z * v[1])
    ty = 2 * (z * v[0] - x * v[2])
    tz = 2 * (x * v[1] - y * v[0])
    return (
        v[0] + w * tx + (y * tz - z * ty),
        v[1] + w * ty + (z * tx - x * tz),
        v[2] + w * tz + (x * ty - y * tx),
    )


def rotate_inverse(q, v):
    """v rotated by the inverse of unit quaternion q (world vector into base_link)."""
    x, y, z, w = q
    return rotate((-x, -y, -z, w), v)


def point_in_world(position, q, offset):
    """World position of a point fixed at `offset` in base_link."""
    r = rotate(q, offset)
    return tuple(position[i] + r[i] for i in range(3))


def depth_z(position, q, offset=(0.0, 0.0, 0.0)):
    """The Bar30's z (negative depth, m): its height in the world, which is what the driver publishes."""
    return point_in_world(position, q, offset)[2]


def altitude(position, q, floor_z, offset=(0.0, 0.0, 0.0), beam=(0.0, 0.0, -1.0)):
    """Distance along the Ping2's beam to a flat floor at floor_z, or None if the beam misses it.

    The beam is a unit vector in base_link (straight down by default).
    """
    origin = point_in_world(position, q, offset)
    d = rotate(q, beam)
    if d[2] > -1e-6:  # pointing level or up: never reaches the floor
        return None
    r = (floor_z - origin[2]) / d[2]
    if r < PING2_MIN_RANGE or r > PING2_MAX_RANGE:
        return None
    return r


def specific_force(q, accel_world):
    """What an accelerometer at rest-frame acceleration accel_world reads, in base_link: a - g."""
    return rotate_inverse(q, (accel_world[0], accel_world[1], accel_world[2] + GRAVITY))


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )
