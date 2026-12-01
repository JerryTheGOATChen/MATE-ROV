# rov_physics_sim

Physics-accurate ROV simulation (Gazebo Harmonic + ROS 2 Jazzy). The ROV is a rigid body with
real gravity, buoyancy and hydrodynamic damping, in a model of the competition diving well.

It is separate from `rov_gazebo_sim`, the velocity-controlled Nav2 demo, which stays untouched.

What's in it (Nov 2026): the ROV floats and trims on real buoyancy, and flies on the robot's own
controls code (Jerry's `thrust_allocator` and `thruster_driver`, with the Z80 thrust curve and a 20 A
current cap) plus depth and heading hold (`rov_hold`) and surfacing on comms loss
(`rov_comms_loss`). It has the Bar30, Ping2 and IMU on the real drivers' topics, and the MATE 2027
Task 2.4 docking bay, cargo payload, gripper and docking camera. Autonomous docking
(`rov_autonomy`) is experimental and doesn't finish yet. Mass properties are placeholders until
Mech's numbers arrive.

## Quickstart (5 minutes)

You need Docker Desktop running (on Windows, with the WSL 2 backend and this repo cloned inside
WSL) and Foxglove (desktop app or app.foxglove.dev). From the repo root, in a Linux or WSL shell:

```bash
src/simulation/rov_physics_sim/sim.sh up     # first run builds the image: 5-15 minutes
```

1. In Foxglove: **Open connection**, **Foxglove WebSocket**, `ws://localhost:8766`. Then the layout
   menu (top right), **Import from file**, `src/simulation/rov_physics_sim/foxglove/rov_sim.json`.
2. Fly it: `src/simulation/rov_physics_sim/sim.sh fly` (keys below), or watch
   `sim.sh demo`.
3. `sim.sh test` runs every package's unit tests; `sim.sh down` stops the sim.

| Key | Does |
|-----|------|
| w / s, a / d, r / f, q / e | Surge, sway, heave, yaw |
| 1-9 | Effort, 10-90 % |
| h, y | Depth hold, heading hold on/off (both start on) |
| g | Gripper open/close on the cargo payload's U-bolt |
| c | Cut / restore comms: the ROV should surface by itself and light up (Task 2.6) |
| p | Autonomous docking (experimental) |
| space, x | Stop, quit |

## Working on it in VS Code (dev container)

1. Open the repo folder in VS Code (on Windows, the clone inside WSL).
2. Press Ctrl+Shift+P, run **Dev Containers: Reopen in Container**.
   The first build downloads several GB and takes 5 to 15 minutes. Rebuild the container
   after pulling changes to `.devcontainer/`.

## Launch

In a terminal inside the container:

```bash
cd /workspace
colcon build --packages-up-to rov_physics_sim
source install/setup.bash
ros2 launch rov_physics_sim sim.launch.py headless:=true
```

| Argument | Default | Description |
|----------|---------|-------------|
| `headless` | `false` | Run Gazebo without its GUI (needed on Windows for now) |
| `station` | `no_wall` | Launch station layout: `no_wall`, `wall_left`, `wall_right`, `both_walls` |
| `spawn_z` | from `pool.yaml` (0) | Spawn height of the ROV's centre; e.g. `-1.0` to drop it in submerged |
| `show_volumes` | `false` | Draw the buoyancy boxes in the Gazebo GUI |
| `vehicle_config`, `pool_config` | packaged files | Use another `vehicle.yaml` or `pool.yaml` |
| `thrusters` | `true` | Add the thrusters and the controls chain |
| `controls` | `jerry` | `jerry`: thrust_allocator + thruster_driver (the robot's); `kenley`: rov_thrust_allocator; `none` |
| `thrusters_config` | `thrust_allocator`'s `config/thrust_allocator.yaml` | Use another thruster layout |
| `depth_hold`, `heading_hold` | `true` | Start with that hold on |
| `props` | `true` | The MATE props under `props:` in `pool.yaml` (docking bay, payload, camera) |
| `sensor_noise` | `true` | Noise and gyro drift on the simulated sensors |
| `foxglove` | `true` | Start a Foxglove bridge |
| `foxglove_port` | `8766` | Its port. 8765 belongs to the team's infrastructure container and `rov_gazebo_sim` |
| `zenoh_router` | `true` under Zenoh | Start a Zenoh router (the team's middleware) |

## View in Foxglove

1. Open Foxglove, click **Open connection**, choose **Foxglove WebSocket**.
2. Enter `ws://localhost:8766` and click Open.
3. Import `foxglove/rov_sim.json` (layout menu, **Import from file**): a 3D view following the ROV
   (`/sim/rov_model`, the thrust arrows `/sim/thruster_markers`, the props `/sim/props`, grids at
   the surface and the floor), the docking camera, and plots of depth, heading and thrust.

## Flying it

The control chain is the real robot's (`controls:=jerry`, the default), with Gazebo in place of
the ESCs and the water:

```text
wrench_teleop -> pilot/wrench -> rov_hold (depth + heading hold) -> controls/wrench
  -> thrust_allocator -> thrusters/forces -> thruster_driver -> thrusters/pulses_us
  -> esc_sim -> Gazebo Thruster systems          (sensor_sim feeds depth and the gyro back to rov_hold)
```

In a second terminal in the container:

```bash
source install/setup.bash
ros2 run rov_physics_sim wrench_teleop          # keys: see the Quickstart table
ros2 run rov_physics_sim wrench_teleop --demo   # scripted tour: dive and hold, surge, sway, yaw, surface
```

The driver holds every thruster at neutral until the ESCs have armed (3 s) and while the e-stop
heartbeat or the forces stop; the teleop sends the heartbeat on `pilot/estop`, which reaches the
driver through `rov_comms_loss` (the driver's input is remapped to `rov/estop`). On the robot,
the bringup needs the same remap for Task 2.6 to work. Thruster layout and limits:
`src/interfacing/thrust_allocator/config/thrust_allocator.yaml`, the thrust curve:
`src/interfacing/thruster_driver/config/thruster_driver.yaml`, hold gains:
`src/action/rov_hold/config/hold.yaml`. The sim reads the same files, so it always agrees with them.

## Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/clock` | `rosgraph_msgs/Clock` | Sim time |
| `/sim/ground_truth` | `nav_msgs/Odometry` | True pose in `world` (surface at z = 0, up is +z) and body-frame velocity, 50 Hz. Same name as `rov_gazebo_sim` |
| `/tf` | `tf2_msgs/TFMessage` | `world` -> `base_link` |
| `/pilot/wrench` (subscribed) | `geometry_msgs/WrenchStamped` | The pilot's force request, to `rov_hold` |
| `/pilot/depth_hold`, `/pilot/heading_hold` | `std_msgs/Bool` | Hold on/off |
| `/controls/wrench` (subscribed, `controls:=jerry`) | `geometry_msgs/WrenchStamped` | Desired force and torque in `base_link`, to `thrust_allocator` |
| `/rov/comms_state`, `/rov/signal_lights` | `std_msgs/String`, `Bool` | Task 2.6: comms-loss state and the "back on the air" lights |
| `/sim/gripper` (subscribed), `/sim/docking/status` | `std_msgs/Bool`, `String` | Task 2.4: gripper command and the docking judge |
| `/docking_bay/camera/image`, `/docking_bay/tags` | `sensor_msgs/Image`, `apriltag_msgs/AprilTagDetectionArray` | The bay camera and its AprilTag detections |
| `/pilot/estop` (subscribed, `controls:=jerry`) | `std_msgs/Bool` | Heartbeat `thruster_driver` needs (false = run); `wrench_teleop` sends it |
| `/thrusters/forces`, `/thrusters/pulses_us` | `std_msgs/Float64MultiArray` | The allocator's forces (N) and the driver's ESC pulses (us); the sim reads the pulses |
| `/rov/cmd_wrench`, `/rov/thruster_pwm` | | The same, for `controls:=kenley` (`rov_thrust_allocator`) |
| `/sim/thruster_force` | `std_msgs/Float64MultiArray` | Thrust per thruster (N), in the allocator's order |
| `/sim/thruster_markers`, `/sim/rov_model` | `visualization_msgs/MarkerArray` | Thrust arrows (1 cm per newton) and the vehicle's volumes and Z80s, in `base_link` |
| `/sensors/depth` | `nav_msgs/Odometry` | Like `pressure_driver`'s Bar30: z = -depth in `odom`, 10 Hz, noise 0.02 m |
| `/sensors/altitude` | `sensor_msgs/Range` | Like `altimeter_driver`'s Ping2: range to the floor in `ping2_link`, 10 Hz, none outside 0.3-50 m |
| `/sensors/camera_down/imu` | `sensor_msgs/Imu` | Like the down D435i: gyro and specific force (gravity included), no orientation, 50 Hz, in `base_link` |

The sensor mounting positions are `sensor_sim` parameters (`bar30_offset`, `ping2_offset`), guesses
until Mech places the sensors. `sensor_noise:=false` turns the noise off.

## The world

`config/pool.yaml` describes the King County diving well (22.86 x 15.54 m, 5.18 m deep), which
MATE told us to plan around, and the team's launch station on one wall. MATE says stations sit
along a pool wall and may have a sidewall on either side, or none in the middle. The `station`
argument picks the layout; the sidewall size and spacing are guesses until MATE's Prop Building
Instructions arrive (Jan/Feb 2027). The ROV starts 0.6 m off the wall, facing into the pool.

## MATE props: Task 2.4 cargo payload docking

Built from the 2027 manual's description (`rov_physics_sim/props.py`, placed by `props:` in
`pool.yaml`; `props:=false` leaves them out):

- **Docking bay**, 4 m out from the station: a 4-inch PVC port, 0.45 m tall, on a 1/2-inch PVC
  base, with MATE's camera 31 cm down inside it looking up (`/docking_bay/camera/image`,
  320 x 240 at 10 Hz). The camera needs offscreen rendering, so the launch adds
  `--headless-rendering`; it runs on the CPU in the container.
- **Cargo payload**, a 5-gallon bucket (about 6 N in water) with a 2-inch pipe 25 cm below it and
  the AprilTag face on the pipe's end. It starts held by its U-bolt in the ROV's gripper, as if
  handed to the ROV at the surface. `g` in `wrench_teleop` opens and closes the gripper; closing
  only grabs the U-bolt within 10 cm of the grip point under the ROV's front.
- **Judge**: `/sim/docking/status` (String) and `/sim/docking/inserted` (Bool): the pipe's tip in
  the port and the gripper open, the manual's definition of success (10 points manual, 20
  autonomous). `/sim/props` draws the port and the payload in Foxglove's 3D panel.

The payload hangs 40 cm below the ROV's front, and the layout can't control pitch, so carrying it
pitches the ROV about 5 degrees at rest and 15-40 degrees when surging hard. The pipe only goes
in when it is within about 1 cm of the port's axis and nearly upright: approach slowly, let the
swing settle, and release just above the rim.

## The vehicle and tuning

Everything tunable lives in `config/vehicle.yaml`: mass, centre of mass, inertia, the buoyant
volumes, and the hydrodynamic coefficients. The model is generated from it at launch, so
there is no SDF to edit. `base_link` is x forward, y left, z up, at the centre of Mech's envelope.

Gazebo computes buoyancy from collision geometry, and its surface (graded) mode only handles
boxes and spheres. So each part that displaces water is a box with the right volume and centre:
the frame rails, the sealed electronics tube, the thrusters and the flotation blocks. Boxes
must not overlap. The visual is the CAD STL (tether removed, decimated) and has no effect on
the physics.

After any change, check the numbers without starting Gazebo:

```bash
ros2 run rov_physics_sim hydrostatics
```

It prints the mass, displaced volume, net buoyancy, centre of buoyancy, BG (how far the centre
of buoyancy sits above the centre of mass; positive means self-righting), the expected trim, and
where the ROV should float.

## Checking trim (M1 acceptance)

With the sim running, in a second terminal:

```bash
ros2 run rov_physics_sim trim_check --settle 30
```

It waits 30 s of sim time, averages the last 5 s of `/sim/ground_truth`, and compares the
depth, roll and pitch with what `hydrostatics` predicts. It exits 0 on a pass. Try it from a
submerged start too: `spawn_z:=-1.0`.

## Joining the team's watod stack

The container uses the team's middleware, Zenoh (`RMW_IMPLEMENTATION=rmw_zenoh_cpp`). Alone, the
launch file starts its own Zenoh router and Foxglove bridge. To share topics with containers
started by `watod up`, which already run both:

1. In `.devcontainer/devcontainer.json`, add `"runArgs": ["--network=host"]` (on Docker Desktop,
   also enable host networking under Settings, Resources, Network) and rebuild the container.
2. Set `ROS_DOMAIN_ID` to watod's value (your UID % 230) before opening the container.
3. Launch with `zenoh_router:=false foxglove:=false`, and use the Foxglove address `watod up`
   prints.

## Tests

```bash
colcon test --packages-select rov_physics_sim && colcon test-result --verbose
```

The unit tests check the configs and the generated SDF without Gazebo: no overlapping volumes,
slightly positive buoyancy, a positive BG, and a valid world for every station layout.
