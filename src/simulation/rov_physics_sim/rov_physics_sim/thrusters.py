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
"""The ROV's thrusters in the sim, read from the real robot's controls config.

Two layouts are understood, so the sim always uses the same file as the code that flies it:
- thrust_allocator's config/thrust_allocator.yaml (Jerry's controls stack): flat
  thruster_positions / thruster_directions arrays and shared max_forward_n / max_reverse_n.
- rov_thrust_allocator's config/thrusters.yaml (Kenley's doc): one block per named thruster.

Pulse widths turn back into thrust through thruster_driver's thrust curve (curve_force_n against
curve_pulse_us), inverted, so the sim's thrusters respond the way the real ESCs and Z80s will.
Without a driver config the map is linear, 1100-1900 us, like Kenley's allocator.

Positions in both files are from the centre of mass, so they are shifted by it to place the
thrusters in base_link.

Plain Python with no ROS imports, so it can be unit tested and run anywhere.
"""

import bisect
import math
from dataclasses import dataclass, field

import yaml

PWM_NEUTRAL = 1500.0
PWM_RANGE = 400.0

# Gazebo Thruster system parameters. They only set how fast the propeller spins for a given thrust
# (F = Ct * rho * w^2 * D^4); the force applied is the command. Z80: ~76 mm propeller.
PROPELLER_DIAMETER = 0.076
THRUST_COEFFICIENT = 0.004422


@dataclass
class Thruster:
    name: str
    position: tuple  # from the centre of mass, base_link axes (m)
    direction: tuple  # unit vector the vehicle is pushed along at positive thrust
    max_forward: float  # N
    max_reverse: float  # N, positive magnitude
    reversed: bool = (
        False  # thruster_driver flips this thruster's force before the curve
    )
    curve_pulse_us: list = field(
        default_factory=list
    )  # thruster_driver's curve, or empty
    curve_force_n: list = field(default_factory=list)

    @property
    def joint(self):
        return f"{self.name}_joint"

    def topic(self, model="rov"):
        return f"/model/{model}/joint/{self.joint}/cmd_thrust"

    def force_from_pulse(self, pulse_us):
        """Thrust (N) an ESC pulse width makes, inverting the driver's curve (or the linear map)."""
        p = float(pulse_us)
        if not math.isfinite(p):
            return 0.0
        if self.curve_pulse_us:
            force = _interp(p, self.curve_pulse_us, self.curve_force_n)
            return -force if self.reversed else force
        norm = max(-1.0, min(1.0, (p - PWM_NEUTRAL) / PWM_RANGE))
        return norm * (self.max_forward if norm >= 0 else self.max_reverse)


def _interp(x, xs, ys):
    """Linear interpolation, holding the end values beyond the table."""
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    i = bisect.bisect_right(xs, x)
    x0, x1, y0, y1 = xs[i - 1], xs[i], ys[i - 1], ys[i]
    return y0 if x1 == x0 else y0 + (x - x0) * (y1 - y0) / (x1 - x0)


def _params(path, node):
    """The ros__parameters block for `node`, whatever namespace wildcard the file uses."""
    with open(path) as f:
        doc = yaml.safe_load(f)
    for key, block in doc.items():
        if key.split("/")[-1] == node:
            return block["ros__parameters"]
    raise KeyError(f"{path} has no parameters for {node}")


def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    if n < 1e-9:
        raise ValueError("a thruster direction is zero")
    return tuple(x / n for x in v)


NAMES_6 = [
    "front_left",
    "front_right",
    "rear_left",
    "rear_right",
    "vert_left",
    "vert_right",
]


def load(allocator_path, driver_path=None):
    """Thrusters in the allocator's order, with the driver's thrust curve if given."""
    try:
        p = _params(allocator_path, "thrust_allocator_node")
    except KeyError:
        p = None
    thrusters = []
    if p is not None and "thruster_positions" in p:  # Jerry's thrust_allocator
        pos, dirs = p["thruster_positions"], p["thruster_directions"]
        n = len(pos) // 3
        names = NAMES_6 if n == 6 else [f"thruster_{i}" for i in range(n)]
        for i in range(n):
            thrusters.append(
                Thruster(
                    name=f"T{i}_{names[i]}" if n == 6 else names[i],
                    position=tuple(float(x) for x in pos[3 * i : 3 * i + 3]),
                    direction=_unit([float(x) for x in dirs[3 * i : 3 * i + 3]]),
                    max_forward=float(p.get("max_forward_n", 35.3)),
                    max_reverse=float(p.get("max_reverse_n", 31.4)),
                )
            )
    else:  # Kenley's rov_thrust_allocator
        p = _params(allocator_path, "thrust_allocator_node")
        for name in p["thruster_names"]:
            t = p[name]
            thrusters.append(
                Thruster(
                    name=name,
                    position=tuple(float(x) for x in t["position"]),
                    direction=_unit([float(x) for x in t["direction"]]),
                    max_forward=float(t["max_forward_thrust"]),
                    max_reverse=float(t["max_reverse_thrust"]),
                )
            )

    if driver_path:
        d = _params(driver_path, "thruster_driver_node")
        pulses = [float(x) for x in d["curve_pulse_us"]]
        forces = [float(x) for x in d["curve_force_n"]]
        reversed_ = d.get("reversed", [False] * len(thrusters))
        if len(reversed_) != len(thrusters):
            raise ValueError(
                f"thruster_driver has {len(reversed_)} thrusters, the allocator {len(thrusters)}"
            )
        for t, r in zip(thrusters, reversed_):
            t.curve_pulse_us, t.curve_force_n, t.reversed = pulses, forces, bool(r)
    return thrusters


def in_base_link(thruster, com):
    """Thruster position in base_link: the config gives it from the centre of mass."""
    return tuple(thruster.position[i] + com[i] for i in range(3))


def sdf(thrusters, com, model="rov", water_density=1000.0):
    """Propeller links, joints and Thruster systems for the <model> element."""
    parts = []
    for t in thrusters:
        pos = " ".join(f"{x:.6g}" for x in in_base_link(t, com))
        axis = " ".join(f"{x:.6g}" for x in t.direction)
        parts.append(
            f"""
  <link name="{t.name}">
    <pose relative_to="base_link">{pos} 0 0 0</pose>
    <inertial>
      <mass>0.001</mass>
      <inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
    </inertial>
  </link>
  <joint name="{t.joint}" type="revolute">
    <parent>base_link</parent>
    <child>{t.name}</child>
    <axis>
      <xyz>{axis}</xyz>
      <limit><lower>-1e16</lower><upper>1e16</upper><effort>-1</effort><velocity>-1</velocity></limit>
    </axis>
  </joint>
  <plugin filename="gz-sim-thruster-system" name="gz::sim::systems::Thruster">
    <namespace>{model}</namespace>
    <joint_name>{t.joint}</joint_name>
    <fluid_density>{water_density}</fluid_density>
    <propeller_diameter>{PROPELLER_DIAMETER}</propeller_diameter>
    <thrust_coefficient>{THRUST_COEFFICIENT}</thrust_coefficient>
    <velocity_control>true</velocity_control>
    <max_thrust_cmd>{t.max_forward}</max_thrust_cmd>
    <min_thrust_cmd>{-t.max_reverse}</min_thrust_cmd>
  </plugin>"""
        )
    return "".join(parts)


def bridge_entries(thrusters, model="rov"):
    """ros_gz_bridge entries that carry each thrust command (std_msgs/Float64, N) to Gazebo."""
    return [
        {
            "ros_topic_name": t.topic(model),
            "gz_topic_name": t.topic(model),
            "ros_type_name": "std_msgs/msg/Float64",
            "gz_type_name": "gz.msgs.Double",
            "direction": "ROS_TO_GZ",
        }
        for t in thrusters
    ]
