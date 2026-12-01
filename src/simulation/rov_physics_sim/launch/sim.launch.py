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
"""Bring up the physics sim: Gazebo, the pool, the ROV, the ROS bridge and Foxglove.

ros2 launch rov_physics_sim sim.launch.py headless:=true station:=wall_left
"""

import os
import tempfile

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
from rov_physics_sim import props
from rov_physics_sim import thrusters as thruster_model
from rov_physics_sim import world as pool_world
from rov_physics_sim.vehicle import Vehicle

PKG = "rov_physics_sim"


def _have(package):
    """Whether a package is installed. rov_hold, rov_comms_loss, rov_autonomy and
    rov_thrust_allocator aren't on main yet, so the sim runs without them when they're missing."""
    try:
        get_package_share_directory(package)
        return True
    except PackageNotFoundError:
        return False


def _lifecycle(package, name, params, remappings=()):
    """A lifecycle node that configures itself at launch and activates once configured."""
    node = LifecycleNode(
        package=package,
        executable=name,
        name=name,
        namespace="",
        parameters=params,
        remappings=list(remappings),
        output="screen",
    )
    configure = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )
    activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=node,
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )
    return [node, activate, configure]


def _setup(context):
    share = get_package_share_directory(PKG)

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    vehicle_cfg = arg("vehicle_config") or os.path.join(share, "config", "vehicle.yaml")
    pool_cfg = arg("pool_config") or os.path.join(share, "config", "pool.yaml")
    vehicle = Vehicle.from_file(vehicle_cfg)
    pool = pool_world.load(pool_cfg)

    spawn_z = arg("spawn_z")
    pose = pool_world.spawn_pose(pool, float(spawn_z) if spawn_z else None)
    mesh = os.path.join(
        share, vehicle.config.get("visual", {}).get("mesh", "meshes/rov_visual.stl")
    )
    # Thrusters (M2): the sim reads the same config files as the controls code that flies it.
    controls = arg("controls")
    if controls not in ("jerry", "kenley", "none"):
        raise ValueError("controls must be jerry, kenley or none")
    if controls == "kenley" and not _have("rov_thrust_allocator"):
        raise RuntimeError(
            "controls:=kenley needs rov_thrust_allocator, which isn't installed"
        )
    if controls == "kenley":
        allocator_cfg = arg("thrusters_config") or os.path.join(
            get_package_share_directory("rov_thrust_allocator"),
            "config",
            "thrusters.yaml",
        )
        driver_cfg = ""
    else:
        allocator_cfg = arg("thrusters_config") or os.path.join(
            get_package_share_directory("thrust_allocator"),
            "config",
            "thrust_allocator.yaml",
        )
        driver_cfg = os.path.join(
            get_package_share_directory("thruster_driver"),
            "config",
            "thruster_driver.yaml",
        )
    use_thrusters = arg("thrusters") == "true"
    thrusters = (
        thruster_model.load(allocator_cfg, driver_cfg or None) if use_thrusters else []
    )

    # MATE 2027 props (Task 2.4 docking): the bay on the floor, the payload in the ROV's gripper.
    cfg_props = pool.get("props", {}) if arg("props") == "true" else {}
    bay_on = cfg_props.get("docking_bay", {}).get("enabled", False)
    camera_on = bay_on and cfg_props["docking_bay"].get("camera", False)
    payload_on = cfg_props.get("cargo_payload", {}).get("enabled", False)
    extra_models = ""
    if bay_on:
        extra_models += props.docking_bay_sdf(pool, camera=camera_on)
    if payload_on:
        tag_png = os.path.join(share, "media", "apriltag", "tag36h11_0.png")
        extra_models += props.payload_sdf(props.payload_pose(pose), tag_texture=tag_png)

    model = vehicle.sdf(
        pose=pose,
        mesh_uri=f"file://{mesh}" if os.path.exists(mesh) else None,
        show_volumes=arg("show_volumes") == "true",
        thrusters=thrusters,
        extra=props.gripper_sdf() if payload_on else "",
    )
    sdf = pool_world.world_sdf(
        pool,
        model,
        station=arg("station"),
        water_density=vehicle.rho,
        extra_models=extra_models,
        sensors=camera_on,
    )

    out_dir = tempfile.mkdtemp(prefix="rov_physics_sim_")
    world_file = os.path.join(out_dir, "rov_world.sdf")
    with open(world_file, "w") as f:
        f.write(sdf)

    # The bridge config: the static topics plus one thrust command per thruster.
    with open(os.path.join(share, "config", "bridge.yaml")) as f:
        bridge = yaml.safe_load(f) + thruster_model.bridge_entries(thrusters)
    bridge += props.bridge_entries(payload=payload_on, camera=camera_on)
    bridge_file = os.path.join(out_dir, "bridge.yaml")
    with open(bridge_file, "w") as f:
        yaml.safe_dump(bridge, f)

    thruster_nodes = []
    if payload_on:
        # The gripper (attach / release the payload's U-bolt) and the Task 2.4 judge
        thruster_nodes.append(
            Node(
                package=PKG,
                executable="docking_sim",
                parameters=[
                    {
                        "pool_config": pool_cfg,
                        "bay": bay_on,
                        "use_sim_time": True,
                    }
                ],
                output="screen",
            )
        )
    skipped = []
    if camera_on and payload_on and controls == "jerry" and not _have("rov_autonomy"):
        skipped.append("rov_autonomy (autonomous docking)")
    elif camera_on and payload_on and controls == "jerry":
        # Autonomous docking (Task 2.4, 20 points): AprilTag detection on the bay camera, and the
        # topside program that flies the payload in. Started by autonomy/dock/start (p in the teleop).
        autonomy_share = get_package_share_directory("rov_autonomy")
        thruster_nodes += [
            Node(
                package="apriltag_ros",
                executable="apriltag_node",
                name="apriltag",
                parameters=[
                    os.path.join(autonomy_share, "config", "apriltag.yaml"),
                    {"use_sim_time": True},
                ],
                remappings=[
                    ("image_rect", "/docking_bay/camera/image"),
                    ("camera_info", "/docking_bay/camera/camera_info"),
                    ("detections", "/docking_bay/tags"),
                ],
                output="screen",
            ),
            Node(
                package="rov_autonomy",
                executable="docking_autonomy",
                parameters=[{"use_sim_time": True}],
                output="screen",
            ),
        ]
    if use_thrusters:
        # The ESCs and thrusters: pulse widths in, thrust in Gazebo out
        thruster_nodes.append(
            Node(
                package=PKG,
                executable="esc_sim",
                parameters=[
                    {
                        "allocator_config": allocator_cfg,
                        "driver_config": driver_cfg,
                        "vehicle_config": vehicle_cfg,
                        "use_sim_time": True,
                    }
                ],
                output="screen",
            )
        )
    if use_thrusters and controls == "kenley":
        # Kenley's allocator: /rov/cmd_wrench -> /rov/thruster_pwm
        thruster_nodes.append(
            Node(
                package="rov_thrust_allocator",
                executable="thrust_allocator_node",
                parameters=[allocator_cfg, {"use_sim_time": True}],
                output="screen",
            )
        )
    if use_thrusters and controls == "jerry":
        # Jerry's controls stack, as the real ROV runs it:
        # controls/wrench -> thrust_allocator -> thrusters/forces -> thruster_driver
        # -> thrusters/pulses_us. The driver runs its fake PWM board, and needs an e-stop
        # heartbeat (false) before it moves anything. Topside's heartbeat (pilot/estop, sent by
        # wrench_teleop) reaches it through rov_comms_loss on rov/estop, so the ROV can still
        # surface on its own when topside goes silent (MATE Task 2.6).
        have_hold = _have("rov_hold")
        have_comms_loss = _have("rov_comms_loss")
        if not have_hold:
            skipped.append(
                "rov_hold (depth and heading hold): pilot/wrench goes straight to the allocator"
            )
        if not have_comms_loss:
            skipped.append("rov_comms_loss (surface on comms loss)")
        thruster_nodes += _lifecycle(
            "thrust_allocator",
            "thrust_allocator_node",
            [allocator_cfg],
            remappings=[] if have_hold else [("controls/wrench", "pilot/wrench")],
        )
        thruster_nodes += _lifecycle(
            "thruster_driver",
            "thruster_driver_node",
            [driver_cfg, {"backend": "fake"}],
            remappings=[("pilot/estop", "rov/estop")] if have_comms_loss else [],
        )
    if use_thrusters and controls == "jerry" and have_comms_loss:
        thruster_nodes.append(
            Node(
                package="rov_comms_loss",
                executable="comms_loss_node",
                parameters=[
                    os.path.join(
                        get_package_share_directory("rov_comms_loss"),
                        "config",
                        "comms_loss.yaml",
                    ),
                    {"use_sim_time": True},
                ],
                output="screen",
            )
        )
    if use_thrusters and controls == "jerry" and have_hold:
        # Depth and heading hold between the pilot and the allocator:
        # pilot/wrench -> controls/wrench. depth_hold:=false / heading_hold:=false start a
        # hold off (the pilot passes straight through); the teleop's h / y keys toggle them.
        thruster_nodes.append(
            Node(
                package="rov_hold",
                executable="hold_node",
                parameters=[
                    os.path.join(
                        get_package_share_directory("rov_hold"), "config", "hold.yaml"
                    ),
                    {
                        "depth.enabled": arg("depth_hold") == "true",
                        "heading.enabled": arg("heading_hold") == "true",
                        "use_sim_time": True,
                    },
                ],
                output="screen",
            )
        )

    headless = arg("headless") == "true"
    # A camera needs rendering even without a GUI: offscreen (EGL) rendering, software if no GPU
    gz_args = (
        ("-r -s " if headless else "-r ")
        + ("--headless-rendering " if headless and camera_on else "")
        + world_file
    )
    return [
        LogInfo(
            msg=f"World written to {world_file} (station {arg('station')}, ROV at {pose[:3]}, "
            f"{len(thrusters)} thrusters)"
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": bridge_file, "use_sim_time": True}],
            output="screen",
        ),
        *[LogInfo(msg=f"Not installed, skipped: {name}") for name in skipped],
        *thruster_nodes,
        # Depth (Bar30), altitude (Ping2) and IMU, on the real drivers' topics
        Node(
            package=PKG,
            executable="sensor_sim",
            parameters=[
                {
                    "pool_config": pool_cfg,
                    "noise": arg("sensor_noise") == "true",
                    "use_sim_time": True,
                }
            ],
            output="screen",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("ros_gz_sim"),
                    "launch",
                    "gz_sim.launch.py",
                )
            ),
            launch_arguments={"gz_args": gz_args}.items(),
        ),
    ]


def generate_launch_description():
    zenoh = os.environ.get("RMW_IMPLEMENTATION", "") == "rmw_zenoh_cpp"

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Run Gazebo without its GUI",
            ),
            DeclareLaunchArgument(
                "station",
                default_value="no_wall",
                description=f"Launch station layout: {', '.join(pool_world.STATIONS)}",
            ),
            DeclareLaunchArgument(
                "spawn_z",
                default_value="",
                description="Spawn height (m); default from pool.yaml",
            ),
            DeclareLaunchArgument(
                "show_volumes",
                default_value="false",
                description="Draw the buoyancy boxes",
            ),
            DeclareLaunchArgument(
                "vehicle_config",
                default_value="",
                description="Override config/vehicle.yaml",
            ),
            DeclareLaunchArgument(
                "pool_config", default_value="", description="Override config/pool.yaml"
            ),
            DeclareLaunchArgument(
                "thrusters",
                default_value="true",
                description="Add the thrusters, the thrust allocator and the ESC stand-in",
            ),
            DeclareLaunchArgument(
                "props",
                default_value="true",
                description="Add the MATE props listed under props: in pool.yaml (docking bay, cargo payload)",
            ),
            DeclareLaunchArgument(
                "depth_hold",
                default_value="true",
                description="Start with depth hold on (controls:=jerry)",
            ),
            DeclareLaunchArgument(
                "heading_hold",
                default_value="true",
                description="Start with heading hold on (controls:=jerry)",
            ),
            DeclareLaunchArgument(
                "sensor_noise",
                default_value="true",
                description="Add Gaussian noise to the simulated depth, altitude and IMU",
            ),
            DeclareLaunchArgument(
                "controls",
                default_value="jerry",
                description="Which controls code flies the sim: jerry (thrust_allocator + "
                "thruster_driver, the real robot's), kenley (rov_thrust_allocator) or none",
            ),
            DeclareLaunchArgument(
                "thrusters_config",
                default_value="",
                description="Override the allocator's thruster layout file",
            ),
            DeclareLaunchArgument(
                "foxglove",
                default_value="true",
                description="Start a Foxglove bridge. Set false when the team's infrastructure container runs one",
            ),
            DeclareLaunchArgument(
                "foxglove_port",
                default_value="8766",
                description="Foxglove bridge port. Not 8765, which infrastructure_bringup and rov_gazebo_sim use",
            ),
            DeclareLaunchArgument(
                "zenoh_router",
                default_value="true" if zenoh else "false",
                description="Start a Zenoh router. Set false when the team's infrastructure container runs one",
            ),
            # The router comes first; Zenoh nodes wait for it.
            ExecuteProcess(
                cmd=["ros2", "run", "rmw_zenoh_cpp", "rmw_zenohd"],
                output="screen",
                condition=IfCondition(LaunchConfiguration("zenoh_router")),
            ),
            OpaqueFunction(function=_setup),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                parameters=[
                    {"port": LaunchConfiguration("foxglove_port"), "use_sim_time": True}
                ],
                output="screen",
                condition=IfCondition(LaunchConfiguration("foxglove")),
            ),
        ]
    )
