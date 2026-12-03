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
"""MATE 2027 product demonstration props, from the `props` section of config/pool.yaml.

Task 2.4, Catch the Pass: Cargo Payload Docking (2027 manual, EXPLORER Part 1; the PIONEER Part 1
was not out yet, and the briefing lists the task for EXPLORER, PIONEER and RANGER alike):
- The docking bay port is a 4-inch PVC pipe standing on the pool floor on a 1/2-inch PVC base,
  with a camera inside it looking up. A team-built bay must be under 60 cm tall with a base under
  50 cm across; MATE's own bay's sizes aren't published, so ours follows those limits.
- The cargo payload is a 5-gallon bucket with corrugated plastic, a 2-inch PVC pipe that goes into
  the port, an AprilTag on the pipe's end, and a #386 U-bolt on top: the only place the ROV may
  hold it. It weighs under 10 N in water and starts at the surface by the side of the pool.
- Manual insertion scores 10 points, autonomous 20: the payload must end up in the port, released.

Gazebo's graded buoyancy only handles boxes, so pipes and the bucket are built from thin boxes
whose volume is the plastic's (open pipes and the bucket fill with water).

Plain Python with no ROS imports, so it can be unit tested and run anywhere.
"""

import math

from rov_physics_sim.world import station_frame

# 4-inch and 2-inch schedule 40 PVC
PORT_OD = 0.1143
PORT_ID = 0.1023
PIPE_OD = 0.0603
PIPE_WALL = 0.0039
WALL = PORT_OD - PORT_ID  # radial wall of the port, x2

# The payload, in its own frame: origin at the bucket's bottom centre, z up.
BUCKET_D = 0.30
BUCKET_H = 0.36
PIPE_BELOW = 0.25  # how far the 2-inch pipe sticks out under the bucket
PIPE_TIP = (0.0, 0.0, -PIPE_BELOW)  # the end with the AprilTag
UBOLT = (0.0, 0.0, BUCKET_H + 0.04)  # where the ROV holds it
PAYLOAD_MASS = (
    1.95  # kg; with ~1.3 L of plastic that is ~6 N in water, under MATE's 10 N
)

# Where the ROV holds the U-bolt, in base_link: under the front of the frame.
GRIPPER = (0.20, 0.0, -0.17)


def bay_frame(config):
    """World x, y of the docking bay's port axis, and the port's height above the floor."""
    bay = config["props"]["docking_bay"]
    (ox, oy), (nx, ny), (lx, ly) = station_frame(config)
    d, off = bay["distance"], bay.get("offset", 0.0)
    return (ox + nx * d + lx * off, oy + ny * d + ly * off), bay["height"]


def port_top_z(config):
    return -config["pool"]["depth"] + config["props"]["docking_bay"]["height"]


def _box(name, size, pos, yaw=0.0, color="0.95 0.95 0.95 1", collide=True):
    pose = f"<pose>{_v(pos)} 0 0 {yaw:.6g}</pose>"
    geom = f"<geometry><box><size>{_v(size)}</size></box></geometry>"
    col = f'<collision name="{name}_c">{pose}{geom}</collision>' if collide else ""
    return (
        f'{col}<visual name="{name}_v">{pose}{geom}'
        f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>"
    )


def _ring(name, r_mid, wall, height, z_mid, n=12, color="0.95 0.95 0.95 1"):
    """A pipe of n flat staves: a hollow cylinder made of boxes."""
    chord = 2 * math.pi * r_mid / n * 1.05
    return "".join(
        _box(
            f"{name}_{k}",
            (wall, chord, height),
            (
                r_mid * math.cos(2 * math.pi * k / n),
                r_mid * math.sin(2 * math.pi * k / n),
                z_mid,
            ),
            2 * math.pi * k / n,
            color,
        )
        for k in range(n)
    )


def docking_bay_sdf(config, camera=True):
    (x, y), h = bay_frame(config)
    floor = -config["pool"]["depth"]
    base = 0.0213  # 1/2-inch PVC
    parts = (
        _ring(
            "port", (PORT_OD + PORT_ID) / 4, WALL / 2, h - base, base + (h - base) / 2
        )
        + _box("base_x", (0.48, base, base), (0, 0, base / 2))
        + _box("base_y", (base, 0.48, base), (0, 0, base / 2))
    )
    # An inserted payload rests its bucket on the rim, so its pipe's tip (25 cm below the bucket)
    # stays above the camera, which sits 31 cm down: MATE wants it at least 15 cm in.
    cam = ""
    if camera:
        # MATE's camera: inside the port, at least 15 cm down, looking straight up.
        # A camera looks along its +x; pitch -90 degrees turns that to +z.
        cam = f"""
    <sensor name="docking_camera" type="camera">
      <pose>0 0 {h - 0.31:.4f} 0 -1.5708 0</pose>
      <always_on>true</always_on>
      <update_rate>10</update_rate>
      <topic>/docking_bay/camera</topic>
      <camera>
        <horizontal_fov>1.4</horizontal_fov>
        <image><width>640</width><height>480</height><format>R8G8B8</format></image>
        <clip><near>0.02</near><far>8</far></clip>
      </camera>
    </sensor>"""
    return f"""<model name="docking_bay"><static>true</static>
  <pose>{x:.4f} {y:.4f} {floor:.4f} 0 0 0</pose>
  <link name="bay">{parts}{cam}
  </link>
</model>"""


def payload_pose(rov_pose):
    """World pose of the payload held at the ROV's gripper (ROV level, at `rov_pose`)."""
    x, y, z, _, _, yaw = rov_pose
    gx, gy, gz = GRIPPER
    ux, uy, uz = UBOLT
    c, s = math.cos(yaw), math.sin(yaw)
    return (
        x + c * gx - s * gy - ux,
        y + s * gx + c * gy - uy,
        z + gz - uz,
        0.0,
        0.0,
        yaw,
    )


TAG_FACE = 0.06  # the AprilTag print on the pipe's end, white border included (m)
TAG_SIZE = (
    TAG_FACE * 8 / 10
)  # its black square, what AprilTag detectors call the tag size


def payload_sdf(pose, tag_texture=None):
    """The payload model. tag_texture: path of the AprilTag image for the pipe's end."""
    t = 0.002  # bucket wall
    r = BUCKET_D / 2
    orange = "0.95 0.45 0.1 1"
    pw = PIPE_WALL
    po = PIPE_OD
    pipe_len = PIPE_BELOW + 0.30  # runs up inside the bucket too
    pipe_mid = -PIPE_BELOW + pipe_len / 2
    parts = (
        _box("wall_n", (BUCKET_D, t, BUCKET_H), (0, r, BUCKET_H / 2), color=orange)
        + _box("wall_s", (BUCKET_D, t, BUCKET_H), (0, -r, BUCKET_H / 2), color=orange)
        + _box(
            "wall_e",
            (t, BUCKET_D - 2 * t, BUCKET_H),
            (r, 0, BUCKET_H / 2),
            color=orange,
        )
        + _box(
            "wall_w",
            (t, BUCKET_D - 2 * t, BUCKET_H),
            (-r, 0, BUCKET_H / 2),
            color=orange,
        )
        + _box(
            "bottom",
            (BUCKET_D - 2 * t, BUCKET_D - 2 * t, t),
            (0, 0, t / 2),
            color=orange,
        )
        # the 2-inch pipe as four staves, so it is open and fills with water
        + _box("pipe_n", (po, pw, pipe_len), (0, (po - pw) / 2, pipe_mid))
        + _box("pipe_s", (po, pw, pipe_len), (0, -(po - pw) / 2, pipe_mid))
        + _box("pipe_e", (pw, po - 2 * pw, pipe_len), ((po - pw) / 2, 0, pipe_mid))
        + _box("pipe_w", (pw, po - 2 * pw, pipe_len), (-(po - pw) / 2, 0, pipe_mid))
        # the U-bolt the ROV holds: visual only
        + _box(
            "ubolt",
            (0.06, 0.01, 0.08),
            (0, 0, BUCKET_H + 0.04),
            color="0.7 0.7 0.7 1",
            collide=False,
        )
    )
    # The AprilTag on the pipe's end, facing down at the docking camera: visual only
    tag_pose = f"<pose>0 0 {-PIPE_BELOW - 0.001:.4f} 0 0 0</pose>"
    tag_geom = (
        f"<geometry><box><size>{TAG_FACE} {TAG_FACE} 0.002</size></box></geometry>"
    )
    if tag_texture:
        tag_mat = (
            "<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>"
            f"<pbr><metal><albedo_map>{tag_texture}</albedo_map></metal></pbr></material>"
        )
    else:
        tag_mat = "<material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>"
    parts += f'<visual name="apriltag_v">{tag_pose}{tag_geom}{tag_mat}</visual>'
    return f"""<model name="cargo_payload">
  <pose>{_v(pose)}</pose>
  <link name="payload">
    <inertial>
      <pose>0 0 0.12 0 0 0</pose>
      <mass>{PAYLOAD_MASS}</mass>
      <inertia><ixx>0.03</ixx><iyy>0.03</iyy><izz>0.025</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
    </inertial>
    {parts}
  </link>
  <plugin filename="gz-sim-hydrodynamics-system" name="gz::sim::systems::Hydrodynamics">
    <link_name>payload</link_name>
    <xU>-2</xU><yV>-2</yV><zW>-2</zW><kP>-0.1</kP><mQ>-0.1</mQ><nR>-0.1</nR>
    <xUabsU>-15</xUabsU><yVabsV>-15</yVabsV><zWabsW>-15</zWabsW><kPabsP>-0.5</kPabsP><mQabsQ>-0.5</mQabsQ><nRabsR>-0.5</nRabsR>
  </plugin>
  <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
    <dimensions>3</dimensions>
    <odom_frame>world</odom_frame>
    <robot_base_frame>cargo_payload</robot_base_frame>
    <odom_topic>/model/cargo_payload/odometry</odom_topic>
    <odom_publish_frequency>20</odom_publish_frequency>
  </plugin>
</model>"""


def gripper_sdf(model="cargo_payload", link="payload"):
    """The ROV's grip on the payload: a joint made and broken on command (attached at spawn)."""
    return f"""
  <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
    <parent_link>base_link</parent_link>
    <child_model>{model}</child_model>
    <child_link>{link}</child_link>
    <attach_topic>/sim/gripper/attach</attach_topic>
    <detach_topic>/sim/gripper/detach</detach_topic>
    <suppress_child_warning>true</suppress_child_warning>
  </plugin>"""


def inserted(tip, bay_xy, top_z, tolerance=None):
    """Whether the payload's pipe is down in the port: its tip (world x, y, z, see PIPE_TIP) inside
    the 4-inch pipe and at least 5 cm below the rim."""
    tol = (PORT_ID - PIPE_OD) / 2 + 0.005 if tolerance is None else tolerance
    off = math.hypot(tip[0] - bay_xy[0], tip[1] - bay_xy[1])
    return off <= tol and tip[2] < top_z - 0.05


def bridge_entries(payload=True, camera=True):
    """ros_gz_bridge entries for the payload's pose, the gripper and the docking camera."""
    entries = (
        []
        if not payload
        else [
            {
                "ros_topic_name": "/sim/payload/ground_truth",
                "gz_topic_name": "/model/cargo_payload/odometry",
                "ros_type_name": "nav_msgs/msg/Odometry",
                "gz_type_name": "gz.msgs.Odometry",
                "direction": "GZ_TO_ROS",
            },
            {
                "ros_topic_name": "/sim/gripper/attach",
                "gz_topic_name": "/sim/gripper/attach",
                "ros_type_name": "std_msgs/msg/Empty",
                "gz_type_name": "gz.msgs.Empty",
                "direction": "ROS_TO_GZ",
            },
            {
                "ros_topic_name": "/sim/gripper/detach",
                "gz_topic_name": "/sim/gripper/detach",
                "ros_type_name": "std_msgs/msg/Empty",
                "gz_type_name": "gz.msgs.Empty",
                "direction": "ROS_TO_GZ",
            },
        ]
    )
    if camera:
        entries += [
            {
                "ros_topic_name": "/docking_bay/camera/image",
                "gz_topic_name": "/docking_bay/camera",
                "ros_type_name": "sensor_msgs/msg/Image",
                "gz_type_name": "gz.msgs.Image",
                "direction": "GZ_TO_ROS",
            },
            {
                "ros_topic_name": "/docking_bay/camera/camera_info",
                "gz_topic_name": "/docking_bay/camera_info",
                "ros_type_name": "sensor_msgs/msg/CameraInfo",
                "gz_type_name": "gz.msgs.CameraInfo",
                "direction": "GZ_TO_ROS",
            },
        ]
    return entries


def _v(values):
    return " ".join(f"{float(x):.6g}" for x in values)
