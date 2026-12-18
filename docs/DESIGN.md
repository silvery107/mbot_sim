# mbot_sim design and interface contract

This document is the single source of truth for every name, topic, frame and
convention in `mbot_sim`. Code must follow it. If code and this file disagree,
fix one of them in the same change.

## 1. Goal and principles

`mbot_sim` lets ROB550 students run the Botlab (Checkpoints 1.4, 2, 3 and the
AprilTag part of 4) on a laptop. Student code from `mbot_ros_labs` must run
**unchanged** on the sim and on the real MBot.

1. **Interface parity.** Everything a student node can observe (topic names,
   message types, QoS, frame ids, TF tree, publish rates, scan timing fields)
   matches the real robot. The reference is the real robot recording
   `mbot_ros_labs/mbot_rosbags/maze1` (Jazzy, firmware v1.1.x) plus the
   firmware source.
2. **Wall clock everywhere.** No `/clock`, no `use_sim_time`. Gazebo runs at
   real-time factor 1. Every message a student node sees is stamped with the
   ROS system clock. The lab code uses `create_wall_timer` and a hard-coded
   `dt`, so sim time would break it.
3. **Replace drivers, reuse everything else.** The sim replaces exactly three
   robot-side drivers: the Pico firmware (`mbot_control_node`), the RPLidar
   driver (`sllidar_node`) and the camera driver (`camera_ros`). It reuses
   `robot_state_publisher`, `joint_state_publisher`, `mbot_description`,
   `mbot_interfaces`, `mbot_navigation` and `mbot_vision` configs unchanged.
4. **Do not modify** `mbot_firmware_ros` or `mbot_ros2_ws`. All sim code lives
   in this repository.
5. **Ideal base.** Wheel-level firmware behaviour (PWM calibration, wheel PID,
   gyrodometry) is not simulated. The base tracks commanded wheel speeds through
   a first-order lag.

## 2. Repository layout

```
mbot_sim/
  docs/DESIGN.md                 this file
  docker/                        Dockerfile, compose.yaml, entrypoint.sh
  .devcontainer/                 devcontainer.json
  mbot_sim_gazebo/               ament_cmake + ament_cmake_python
    package.xml, CMakeLists.txt
    mbot_sim_gazebo/             python module (installed with ament_python_install_package)
      __init__.py
      world_builder.py           layout -> SDF world + ground-truth occupancy grid
      urdf_injector.py           mbot_description URDF -> Gazebo-ready URDF
      layout.py                  layout YAML schema + validation
      floor_assets.py            terrazzo floor texture and mesh of the worlds
      mesh_simplify.py           lighter copy of the chassis mesh for the Gazebo window
      tag_markers.py             node: AprilTag detections -> RViz markers on /sim/tag_markers
    scripts/
      make_world                 CLI wrapper around world_builder (installed to lib/)
      make_sim_urdf              CLI wrapper around urdf_injector (installed to lib/)
      tag_markers                wrapper around the tag_markers node (installed to lib/)
    layouts/                     *.yaml world layouts
    maps/                        occupancy maps used by layouts (pgm + yaml)
    config/bridge.yaml.in        ros_gz_bridge topic template (rendered per world by the launch)
    config/emulators.yaml        default emulator parameters
    launch/sim_bringup.launch.py the one command students run instead of mbot_bringup
    launch/sim_apriltag.launch.py  mbot_vision apriltag pipeline without camera_ros, plus tag_markers
    rviz/sim.rviz, rviz/sim_camera.rviz (adds the camera image, used with camera:=true),
      all at 15 FPS (half the CPU of RViz's default 30)
    test/                        pytest tests (no Gazebo needed)
  mbot_sim_emulators/            ament_cmake, C++17, rclcpp
    src/base_emulator.cpp        executable: base_emulator (node name mbot_control_node)
    src/lidar_emulator.cpp       executable: lidar_emulator (node name sllidar_node)
    include/mbot_sim_emulators/*.hpp   pure, ROS-free helpers (testable)
    test/                        gtest unit tests for the helpers
  mbot_sim_tools/                ament_python
    mbot_sim_tools/contract.py   live interface check against the reference contract
    mbot_sim_tools/doctor.py     environment self-check (RTF, rates, camera stages, GL, memory)
    mbot_sim_tools/bench.py      real-time capacity and CPU use per process group
    mbot_sim_tools/gt_eval.py    ground-truth evaluation helpers
    contract/maze1_contract.yaml reference contract extracted from the maze1 bag
```

## 3. Runtime architecture

```
student nodes + reused nodes (robot_state_publisher, joint_state_publisher,
slam_toolbox, map_server, image_proc, apriltag_node)
        |  /cmd_vel /odom /tf /imu /scan /encoders /motor_vel /camera/*
mbot_control_node (base_emulator)   sllidar_node (lidar_emulator)
        |  /sim/cmd_vel_applied  /sim/joint_states  /sim/ground_truth  /sim/imu
ros_gz_bridge (parameter_bridge, override_timestamps_with_wall_time: true)
        |
gz sim server (Gazebo Harmonic, headless, RTF 1)  world from layout, robot from injected URDF
```

## 4. Robot-facing interface (must match the real robot)

Measured on the real robot (maze1 bag) unless noted.

| Topic | Type | Publisher (sim) | QoS | Rate | Frame |
|---|---|---|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | students | sub: reliable, depth 10 | | |
| `/odom` | nav_msgs/Odometry | base_emulator | reliable, volatile, depth 10 | 23.6 Hz | `odom` -> child `base_footprint`, all covariances 0 |
| `/tf` odom->base_footprint | tf2_msgs/TFMessage | base_emulator (via tf2_ros::TransformBroadcaster) | reliable | same instant and stamp as each `/odom` | |
| `/imu` | sensor_msgs/Imu | base_emulator | best effort, depth 10 | 94.5 Hz | `base_link`, covariances 0 |
| `/encoders` | mbot_interfaces/Encoders | base_emulator | best effort | 50 Hz | |
| `/motor_vel` | mbot_interfaces/MotorVelocity | base_emulator | best effort | 100 Hz | |
| `/battery_adc` | mbot_interfaces/BatteryADC | base_emulator | best effort | 5 Hz | |
| `/motor_vel_cmd` | mbot_interfaces/MotorVelocity | students | sub reliable | | |
| `/motor_pwm_cmd` | mbot_interfaces/MotorPWM | students | sub reliable | | |
| `/reset_odometry` | std_srvs/Trigger (service) | base_emulator | | | message "Odometry reset to (0, 0, 0)" |
| `/lidar_power` | std_srvs/SetBool (service) | base_emulator | | | forwards to lidar via `/sim/lidar_power` (std_msgs/Bool) |
| `/scan` | sensor_msgs/LaserScan | lidar_emulator | reliable, volatile, depth 10 | 10.2-10.5 Hz | `lidar_link` |
| `/tf_static`, wheel `/tf` | | robot_state_publisher + joint_state_publisher | | as on robot | |
| `/camera/image_raw`, `/camera/camera_info` | sensor_msgs/Image, CameraInfo | camera_relay (camera worlds only) | reliable | 10 Hz target (6-8 Hz with CPU rendering) | `camera`, one shared stamp per pair |

Only `base_emulator` publishes `odom -> base_footprint`. The Gazebo DiffDrive
TF must never be bridged.

### 4.1 Wheel sign conventions (copied from the firmware)

Array index 0 = left, 1 = right, 2 = unused (always 0).
The firmware mirrors the right wheel: driving straight forward gives
`motor_vel[0] > 0` and `motor_vel[1] < 0`, and the right encoder ticks decrease.
Body velocity from measured wheel speeds `wl`, `wr` (firmware convention):
`vx = R (wl - wr) / 2`, `wz = R (-wl - wr) / (2 B)`.
Inverse kinematics for `/cmd_vel`: `wl = (vx - B wz) / R`, `wr = (-vx - B wz) / R`.
`/motor_vel_cmd` uses the same convention. `/motor_pwm_cmd` (range -1..1) is
mapped to a wheel speed command `pwm * max_wheel_speed` with the same signs.
The most recently received command type wins, as on the firmware.

### 4.2 Nominal geometry (firmware `mbot_classic_config.h`)

`R = 0.04183 m` wheel radius, `B = 0.085 m` base radius (half track),
`3744` encoder ticks per wheel revolution (gear 78 x resolution 48).

### 4.3 IMU conventions (measured)

- `angular_velocity.z` has the same sign as `/odom` `twist.angular.z`
  (counter-clockwise positive). Stationary gyro bias about 0.004 rad/s,
  noise std about 0.005 rad/s.
- The accelerometer reports the **negated specific force** on every axis:
  `linear_acceleration.z` is about -9.76 at rest and forward acceleration
  reads as negative x (maze1 bag, slope about -0.8). Accel noise std about
  0.15 m/s^2.
- `orientation` is a fused absolute quaternion. The sim publishes
  `yaw = ground_truth_yaw + imu_yaw_offset` (constant random offset per seed)
  plus small noise, roll = pitch = 0.

### 4.4 LaserScan conventions (measured)

- 1080 beams, `angle_min = -pi`, `angle_max = +pi`,
  `angle_increment = 2 pi / 1079` (both ends point the same way).
- `range_min = 0.05`, `range_max = 12.0` in the header. No-return beams are `+inf`
  (about 7 % of beams in the maze). `intensities` has 1080 entries.
- `header.stamp` = scan start time. The message is published after the sweep
  ends (receive lag about 0.098 s).
- `scan_time` about 0.0965 s, `time_increment = scan_time / (N - 1)`.
- `lidar_link` is mounted with yaw 3.14 (URDF) relative to `base_link`.
  The lab code adds pi to every beam ("backward mounted lidar").
- **Beam time order** is a parameter `beam_time_order`:
  `reverse` (default) means index N-1 is measured first and index 0 last.
  This follows the sllidar driver: RPLidar spins clockwise with clockwise raw
  angles, nodes are sorted ascending by raw angle, and with `angle_compensate`
  the data are written reversed (`ranges[N-1-i] = nodes[i]`), giving
  `angle = pi - raw`. `forward` means index 0 first. Must be confirmed on a
  real robot (open item).

## 5. Sim-internal topics

| ROS topic | Type | Gazebo side | Direction |
|---|---|---|---|
| `/sim/cmd_vel_applied` | geometry_msgs/Twist | `/model/mbot/cmd_vel` (gz.msgs.Twist) | ROS -> GZ |
| `/sim/joint_states` | sensor_msgs/JointState | `/world/<world>/model/mbot/joint_state` (gz.msgs.Model) | GZ -> ROS |
| `/sim/ground_truth` | nav_msgs/Odometry | `/model/mbot/odometry` (gz.msgs.Odometry), 200 Hz | GZ -> ROS |
| `/sim/imu` | sensor_msgs/Imu | `/model/mbot/imu` (gz.msgs.IMU) | GZ -> ROS |
| `/sim/camera/image_raw` | sensor_msgs/Image | `/camera/image_raw` | GZ -> ROS (camera worlds) |
| `/sim/camera/camera_info` | sensor_msgs/CameraInfo | `/camera/camera_info` | GZ -> ROS (camera worlds) |
| `/sim/lidar_power` | std_msgs/Bool | none | base_emulator -> lidar_emulator |

The bridge runs with `override_timestamps_with_wall_time: true`, so every
bridged message carries a wall-clock stamp.

`/sim/ground_truth` gives the pose of `base_footprint` in the **world** frame
(layout coordinates). If Gazebo reports it relative to the spawn pose, the
emulators add the spawn pose (parameter `ground_truth_is_relative`).

The `/sim/*` namespace is for the sim only. Student code must not use it.

## 6. Layout file (worlds)

A layout is a YAML file in `mbot_sim_gazebo/layouts/`. All coordinates are in
metres in the world frame. Two kinds:

```yaml
name: maze1
kind: occupancy            # build walls from an occupancy map
map: maps/maze1.yaml       # ROS map_server YAML, relative to the layout file
occupied_threshold: 0.65   # optional, defaults to the map's occupied_thresh
wall_height: 0.25          # optional, default 0.25
fill_enclosed_unknown: true  # treat small enclosed unknown blobs (posts) as solid
spawn: {x: 0.0, y: 0.0, yaw: 0.0}
tags: []                   # optional, see below
```

```yaml
name: grid_maze_example
kind: segments             # build walls from line segments
wall_height: 0.25          # defaults for every wall
wall_thickness: 0.02
walls:
  - {from: [0.0, 0.0], to: [1.83, 0.0]}               # optional thickness, height
boxes:                     # rectangular solids (posts, crates)
  - {center: [0.61, 0.61], size: [0.05, 0.05, 0.25], yaw: 0.0}
tags:                      # AprilTag planes (camera worlds), Custom48h12
  - {id: 1, position: [0.5, 0.0, 0.1], yaw: 1.5708, size: 0.054}
spawn: {x: 0.3, y: 0.3, yaw: 0.0}
ground_truth_resolution: 0.01   # for the rasterized ground-truth grid
```

`map` is resolved against the layout file's directory, then its parent. Optional
keys not shown above: `fill_max_area` (occupancy, default 0.05 m^2, the largest
unknown blob that `fill_enclosed_unknown` fills) and `ground_truth_margin`
(segments, default 0.25 m of free border around the solids). `spawn` defaults
to the origin. Unknown keys are rejected.

`world_builder` outputs, into an output directory:
- `world.sdf`: the Gazebo world (see 7.1),
- `ground_truth.pgm` + `ground_truth.yaml`: a map_server-format occupancy grid
  (occupied = 0, free = 254, unknown = 205, trinary, `free_thresh` 0.196 so that
  map_server keeps 205 unknown) of everything solid at lidar height. The lidar
  emulator treats unknown cells as free,
- `spawn.yaml`: `{x, y, yaw}`.

For `kind: occupancy` the ground-truth grid is the input map with enclosed
unknown blobs filled. Gazebo collision geometry is built from the same grid by
merging occupied cells into as few axis-aligned rectangles as practical
(greedy row-run merge), so lidar and physics see identical geometry.

## 7. Gazebo content

### 7.1 World SDF

- Physics: `max_step_size 0.005`, `real_time_factor 1.0`, dartsim. Each step
  has a fixed cost in Gazebo, so the step sets the headroom: 4.9 times real
  time at 1 ms, 21.7 at 5 ms on 8 laptop-class cores. The IMU (100 Hz),
  joint states and ground truth (200 Hz) and the camera (10 Hz) all update
  on whole steps.
- World systems: Physics, UserCommands, SceneBroadcaster, Imu. Add Sensors
  (`render_engine ogre2`) only when `camera: true`.
- Looks of the lab maze: a warm sun from behind the default Gazebo view, a
  soft fill light from the opposite side, no grid. The sun casts shadows
  only with `shadows: true`: in software rendering they cost more than
  anything else in the camera image and the Gazebo window.
- Ground plane with friction 1.0. Its visual is a 20 m terrazzo floor
  centred on the maze (`meshes/floor.obj`, texture repeated every metre).
  The texture `materials/textures/terrazzo.png` is drawn by `floor_assets`
  at build time, so the repository holds no image files.
- One static model `maze` holding all walls and boxes (collision + visual):
  walls yellow, boxes (the posts) blue, as the lab's plastic maze panels.
- World name = layout `name` (used in the joint_state topic).
- Camera worlds only: one static model `tag_<id>` per layout tag. The plate
  is a quad mesh (`meshes/tag_<id>_<size>.obj`, printed side faces +x of the
  model, explicit texture coordinates so the image is never mirrored) with
  the texture `materials/textures/tag48_12_<id>.png` as both albedo and
  emissive map, so black stays black under any light. Textures are rendered
  by libapriltag itself (`tagCustom48h12_create`, `apriltag_to_image`), with
  a one-cell white margin. Tags 1..9 carry the nested tag 10 x id in their
  2 x 2 cell centre, as the course prints them (`tags_custom48h12.yaml`).

### 7.2 Injected robot URDF

`urdf_injector` takes the xacro output of
`mbot_description/urdf/mbot_classic.urdf.xacro` and adds, without renaming any
existing link or joint:
- `<inertial>` on every link that has geometry (total mass about 1.2 kg:
  chassis 1.0, wheels 0.05 each, caster 0.01),
- corrected collisions: chassis box 0.195 x 0.13 x 0.08 centred at
  (-0.0325, 0, 0.01) in `base_link` (its front face at x 0.065 covers the
  camera, so the camera cannot poke through a wall), wheel spheres r = R_true centred on the
  joint (the original cylinder is offset 0.0115 m outward, and a cylinder
  lets the contact move to either rim, which changed the effective track by
  about 8 % in Gazebo tests),
- a caster: link `caster_link`, fixed joint to `base_link` at (-0.11, 0, -0.030),
  sphere r = 0.012, frictionless (mu = mu2 = 0),
- wheel joint `<limit effort="10" velocity="40"/>` and small damping,
- visuals: `simple` replaces the 29 MB chassis mesh (about 530k triangles) by a
  box. `mesh` points the chassis visual at a copy that `mesh_simplify` builds
  once per world (vertex clustering at 2 mm per material, about 28k
  triangles, same frame), which costs the Gazebo window no more than the
  box. The copy keeps the CAD colors except the RPLidar, which the CAD file
  draws grey (`CHASSIS_COLORS`). The wheels use their own near-black
  material, because mbot_description's "black" is 0.2 grey and Gazebo's
  lights show it light grey. RViz shows mbot_description unchanged,
- Gazebo plugins: DiffDrive (nominal R, 2B, topic `/model/mbot/cmd_vel`,
  odom/tf on unused topics), JointStatePublisher (wheel joints, 200 Hz), OdometryPublisher
  (`/model/mbot/odometry`, 200 Hz, dimensions 2), an IMU sensor on `base_link`
  (topic `/model/mbot/imu`, 100 Hz), and when `camera: true` a camera sensor on
  a new body-convention link `camera_gz` (same origin as `camera`, rpy 0) with
  `gz_frame_id camera`, 640 x 480, rgb8, 10 Hz, topic `/camera/image_raw`,
  no multisampling (`anti_aliasing 0`: it cost 0.17 core in software rendering
  and did not change detection).
- Per-seed geometry perturbation: true wheel radii and track differ from
  nominal by up to `geometry_error` (default 1 %), so odometry drifts like a
  real robot while DiffDrive still uses nominal values.

## 8. Emulator nodes

### 8.1 base_emulator (`mbot_control_node`)

Parameters (defaults in `config/emulators.yaml`):
`wheel_radius 0.04183`, `base_radius 0.085`, `ticks_per_rev 3744`,
`loop_rate 100.0`, `odom_rate 23.6`, `imu_rate 94.5`, `encoders_rate 50.0`,
`motor_vel_rate 100.0`, `cmd_timeout 1.0`, `wheel_time_constant 0.10`,
`max_wheel_speed 30.0` (rad/s), `gyro_noise_std 0.005`, `gyro_bias_std 0.004`,
`accel_noise_std 0.15`, `seed 0`, `ground_truth_is_relative false`,
`spawn_x/spawn_y/spawn_yaw 0`.

`odom_rate` and `imu_rate` follow the rates measured on the robot (maze1 bag),
not the firmware timers (25 and 100 Hz). Student code then sees the robot's
rates, and the contract check stays inside its band when the host is busy.

Behaviour per loop tick (`loop_rate`, wall timer):
1. Select the active command (last received type). If older than `cmd_timeout`,
   target wheel speeds are 0.
2. Low-pass the target wheel speeds with `wheel_time_constant`, clamp to
   `max_wheel_speed`, convert with the **nominal** forward kinematics to a body
   twist and publish it on `/sim/cmd_vel_applied`.
3. Read the latest `/sim/joint_states` wheel positions. Convert to integer
   encoder ticks (`floor(angle * ticks_per_rev / 2 pi)`, right wheel negated).
   Integrate odometry from tick deltas with nominal R and B using the firmware
   forward-Euler update (`x += vx cos(theta) dt`, ...), wrap theta.
4. Publish `/odom` + TF, `/imu`, `/encoders`, `/motor_vel`, `/battery_adc` at
   their rates, stamped with `now()` (wall clock). `/odom` and its TF carry the
   wall-clock stamp of the joint sample behind the pose when it is at most
   20 ms old (the firmware stamps at encoder read time), else `now()`.

`/imu` is built from `/sim/imu` (gyro, accel) with bias and noise added and the
accel sign convention of 4.3. If `/sim/imu` is missing it falls back to the
ground-truth twist. `/reset_odometry` zeroes x, y, theta.

### 8.2 lidar_emulator (`sllidar_node`)

Parameters: `map_yaml` (ground-truth grid from world_builder, required),
`frame_id lidar_link`, `base_frame base_footprint`, `num_beams 1080`,
`scan_period 0.0975`, `range_min 0.05`, `range_max 12.0`,
`min_valid_range 0.15` (closer returns become +inf), `max_valid_range 6.0`
(farther returns become +inf), `range_noise_std 0.004`,
`range_noise_rel 0.002`, `dropout_prob 0.03`, `grazing_dropout_deg 70`,
`distortion true`, `beam_time_order reverse`, `seed 0`,
`ground_truth_is_relative false`, `spawn_x/spawn_y/spawn_yaw 0`,
`intensity 47.0`.

Behaviour:
1. Keep a ring buffer (2 s) of ground-truth poses from `/sim/ground_truth`.
2. Look up the static transform `base_footprint -> lidar_link` from TF once
   (fallback: z 0.18379, yaw 3.14).
3. A scan starts every `scan_period`. For beam i, the measurement time is
   `t_i = t_start + k_i * scan_time / (N - 1)` with `k_i = N-1-i` for
   `reverse` and `k_i = i` for `forward`; `scan_time = scan_period`.
   With `distortion: false` every beam uses the pose at `t_start`, and
   `scan_time = time_increment = 0` are published.
4. For each beam: interpolate the base pose at `t_i`, compose with the lidar
   mount, cast a 2D ray at world angle `yaw_lidar(t_i) + angle_min + i * inc`
   through the grid with exact cell-boundary DDA, apply noise, min/max and
   dropout rules.
5. Publish once `t_start + scan_time` has passed and the ground truth covers it,
   with `header.stamp = t_start`.
6. `/sim/lidar_power` false stops publishing, true resumes.

### 8.3 camera_relay (`camera`, camera worlds only)

The bridge stamps every message with the wall clock on arrival, so an image
and its camera_info would carry different stamps, and the exact-time
synchronisation of image_proc and apriltag_ros would never fire. camera_relay
subscribes to `/sim/camera/image_raw` and `/sim/camera/camera_info` and, for
every image, publishes it on `/camera/image_raw` (frame `camera`) and the
latest camera_info on `/camera/camera_info` with the image's header.

## 9. Launch

`ros2 launch mbot_sim_gazebo sim_bringup.launch.py world:=maze1`
arguments: `world` (layout name or path), `seed` (0), `camera` (false),
`gui` (false), `distortion` (true), `visual` (auto: mesh with gui, else simple), `geometry_error` (0.01),
`rviz` (false), `shadows` (false).
Starts: world build (OpaqueFunction, output under `/tmp/mbot_sim/<world>/`, where
`<world>` is the layout `name`), `gz sim -s -r [--headless-rendering] world.sdf`
(+ `gz sim -g` if gui), `ros_gz_sim create` (without `-world`, so it waits for the server) with the injected URDF
at the spawn pose, `ros_gz_bridge parameter_bridge` with `config/bridge.yaml.in`
rendered into `/tmp/mbot_sim/<world>/bridge.yaml` (world name filled in, camera
entries only with `camera:=true`), `robot_state_publisher` (original xacro, exactly
as `mbot_bringup`), `joint_state_publisher`, `base_emulator`, `lidar_emulator`.
`GZ_SIM_RESOURCE_PATH` is extended with the share directories so
`package://mbot_description/...` meshes resolve.

## 10. Container

- Base `ros:jazzy-ros-base` (multi-arch amd64 + arm64).
- Apt: ros-gz, robot-state-publisher, joint-state-publisher, xacro, slam-toolbox,
  navigation2, nav2-bringup, image-proc, apriltag-ros, camera-calibration,
  foxglove-bridge, teleop-twist-keyboard, rviz2, tf2-tools, rqt-image-view.
- Underlay `/opt/mbot_ws`: `mbot_interfaces`, `mbot_description`,
  `mbot_navigation`, `mbot_vision` (copied from the build context) and
  `mbot_sim`. `sllidar_ros2` and `camera_ros` are not built.
- Student overlay `/ws`, with their `mbot_ros_labs` fork mounted at `/ws/src/mbot_ros_labs`.
- Environment: `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` by default.
- Visualisation: foxglove_bridge on port 8765 (host Foxglove app), optional noVNC image.

## 11. Open items

- Confirm `beam_time_order` on a real robot (spin in place next to a corner).
- **apriltag_ros memory:** measured 4.6 GB RSS for `apriltag_node` with
  Custom48h12 and `max_hamming: 0` in the Jazzy container. This also applies
  to the Pi on the real robot. Not fixed in the sim yet.
- Lab maze panel dimensions and the Checkpoint 1 / competition layouts (TA).
- A real camera `ost.yaml` for sim intrinsics (TA).

Resolved in Gazebo (Jazzy container, 2026-11-15):
- gz OdometryPublisher reports the **world** pose (`ground_truth_is_relative`
  stays false, checked with a spawn away from the origin).
- `override_timestamps_with_wall_time` works in the Jazzy ros_gz_bridge.
- JointStatePublisher honours `<update_rate>` (200 Hz measured).
- Both wheel joint angles increase when driving forward, and `/encoders`
  follows the firmware signs (left up, right down).
