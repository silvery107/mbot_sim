# mbot_sim

A Gazebo Harmonic simulator of the ROB550 MBot (classic) for the Botlab on
ROS 2 Jazzy. Student code from `mbot_ros_labs` runs **unchanged** on the sim
and on the real robot: topics, message types, QoS, frame ids, TF tree, rates
and scan timing match the real robot. Everything runs on the wall clock (no
`/clock`, no `use_sim_time`).

![The MBot exploring the grid_maze_example world in Gazebo and RViz](docs/images/cover.jpg)

*The course's exploration launch mapping `grid_maze_example`. Left: Gazebo,
with the lab's yellow maze panels and blue posts. Right: RViz, with the
robot's camera image (AprilTag 2 detected, outlined in green) and the map
slam_toolbox is building.*

The sim replaces only the three robot drivers: the Pico firmware
(`mbot_control_node`), the RPLidar driver (`sllidar_node`) and the camera
driver. Everything else (`robot_state_publisher`, `joint_state_publisher`,
`mbot_description`, `mbot_interfaces`, `mbot_navigation`, `mbot_vision`) is
reused as is. The full interface contract is in [docs/DESIGN.md](docs/DESIGN.md).

| Package | Contents |
|---|---|
| `mbot_sim_gazebo` | layouts, world builder, URDF injector, bridge config, `sim_bringup.launch.py` |
| `mbot_sim_emulators` | `base_emulator` (as `mbot_control_node`) and `lidar_emulator` (as `sllidar_node`) |
| `mbot_sim_tools` | interface contract check, environment doctor, ground-truth evaluation |

## Getting the code

The image is built from the directory that holds the three repositories side by side:

```
Codebase/
  mbot_ros2_ws/     robot workspace (read only for the sim)
  mbot_ros_labs/    your lab code, mounted into the container
  mbot_sim/         this repository
```

Clone them next to each other. `mbot_ros2_ws` and `mbot_ros_labs` come from the
course GitLab unchanged (students clone their own fork of `mbot_ros_labs`). The
sim does not need `mbot_firmware_ros` or the git submodules of `mbot_ros2_ws`.

```bash
mkdir Codebase && cd Codebase
git clone https://gitlab.eecs.umich.edu/rob550-f25/mbot_ros2_ws.git
git clone https://gitlab.eecs.umich.edu/rob550-f25/mbot_ros_labs.git
git clone https://github.com/silvery107/mbot_sim.git
```

This version was tested with `mbot_ros2_ws` 1.0.4 (commit `408deda`) and
`mbot_ros_labs` commit `30a2ec4`. Check [STATUS.md](STATUS.md) for what has
been verified so far.

## Quick start

1. Build the image (once, and after pulling sim updates):
   ```bash
   cd mbot_sim/docker
   MBOT_UID=$(id -u) MBOT_GID=$(id -g) docker compose build
   ```
   On macOS and Windows the ids do not matter and plain `docker compose build` is fine.
2. Start the container and open a shell (repeat `exec` for more terminals):
   ```bash
   docker compose up -d sim
   docker compose exec sim bash
   ```
   VS Code users can instead open `mbot_sim` and run **Dev Containers: Reopen in Container**.
3. Build your lab code. `/ws` plays the role of `~/mbot_ros_labs` on the robot:
   ```bash
   cd /ws && colcon build && source install/setup.bash
   ```
4. Start the simulated robot:
   ```bash
   ros2 launch mbot_sim_gazebo sim_bringup.launch.py world:=maze1
   ```
5. Visualise with Foxglove. In a second terminal run
   ```bash
   ros2 launch foxglove_bridge foxglove_bridge_launch.xml
   ```
   then in the Foxglove app on your computer choose **Open connection**,
   **Foxglove WebSocket**, `ws://localhost:8765`.
6. Drive it: `ros2 run teleop_twist_keyboard teleop_twist_keyboard`.
7. Optional check that everything works (about 20 s, drives the robot a bit):
   ```bash
   ros2 run mbot_sim_tools mbot_sim_selftest --world maze1
   ```
   It compares stamps, encoder signs, odometry and lidar scans with Gazebo
   ground truth and prints `SELFTEST PASS` when all is well.

Stop everything with `docker compose down`. Your code lives on the host in
`mbot_ros_labs`, so nothing is lost, but `down` deletes the container: run
`colcon build` in `/ws` again after the next `up`.

## Sim versus robot

Only the driver launch commands change (bringup and the camera). Every other command in the lab handouts is the same.

| On the robot | In the sim |
|---|---|
| `ros2 launch mbot_bringup mbot_bringup.launch.py` | `ros2 launch mbot_sim_gazebo sim_bringup.launch.py world:=maze1` |
| `cd ~/mbot_ros_labs` | `cd /ws` |
| RViz on NoMachine | Foxglove on `ws://localhost:8765`, or `rviz:=true` with a display |
| `ros2 launch mbot_vision apriltag.launch.py` | add `camera:=true` to the bringup, then `ros2 launch mbot_sim_gazebo sim_apriltag.launch.py` |

Topics under `/sim/` are internal to the simulator. Student code must not use them.

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `world` | `maze1` | layout name in `mbot_sim_gazebo/layouts/`, or a path to a layout YAML |
| `seed` | `0` | seed for sensor noise, IMU bias and geometry error |
| `camera` | `false` | add the camera (`/camera/image_raw`, `/camera/camera_info`) |
| `gui` | `false` | start the Gazebo GUI. Only where the shell has a display: in the `sim` container use the `gui` service instead (see Troubleshooting) |
| `distortion` | `true` | lidar beams measured over the sweep, as on the real RPLidar |
| `visual` | `auto` | `mesh` draws the real chassis in Gazebo, `simple` a box instead of the 29 MB mesh, `auto` uses `mesh` only with `gui:=true` |
| `geometry_error` | `0.01` | max relative error of the true wheel radii and track |
| `rviz` | `false` | start RViz. Same display rule as `gui` |
| `rviz_config` | `sim` (`camera` with `camera:=true`) | RViz layout: `sim` (robot, scan and odometry in `odom`), `camera` (in `odom`: robot, scan, map, AMCL particles, Nav2 plan, and the camera image with each detected tag outlined in green, with its axes and id), `navigation` (map frame, map, AMCL particles and the Nav2 plan, with 2D Pose Estimate), or a path to an `.rviz` file |

With `gui:=true` and `rviz:=true` the Gazebo window opens on the left half of
the primary monitor and RViz on the right half. Both views are fitted to the
walls of the world, and RViz shows only its 3D view (and the camera image).
The layouts come from `config/gui.config.in` and `rviz/*.rviz`.

Generated files (`world.sdf`, `mbot.urdf`, `bridge.yaml`, `ground_truth.pgm/yaml`,
`spawn.yaml`, `gui.config`, the RViz layout) are written to `/tmp/mbot_sim/<world>/`
on every launch.

## Worlds

| Name | Kind | Description |
|---|---|---|
| `maze1` | occupancy | the Botlab maze of the `mbot_rosbags/maze1` recording (default) |
| `maze2` | occupancy | a second Botlab maze, from the `mbot_nav/maps/maze2` SLAM map |
| `grid_maze_example` | segments | example 3 x 3 grid maze with posts and AprilTags (use `camera:=true`), a template for segment layouts |

### Adding a layout

1. Copy an existing file from `mbot_sim_gazebo/layouts/` and edit it. The schema is in
   [docs/DESIGN.md section 6](docs/DESIGN.md#6-layout-file-worlds):
   `kind: occupancy` builds walls from a map_server map (`.pgm` + `.yaml` in `maps/`),
   `kind: segments` builds them from wall segments and boxes. All coordinates are metres.
2. Check it with `ros2 run mbot_sim_gazebo make_world /path/to/my_world.yaml`, which
   validates the layout and writes the world files to `/tmp/mbot_sim/<name>/`. Then
   run it without rebuilding: `ros2 launch mbot_sim_gazebo sim_bringup.launch.py world:=/path/to/my_world.yaml`.
3. To ship it, add the file to `layouts/` (and its map to `maps/`) and rebuild the image.

## Known gaps

- **Camera rate.** Gazebo renders the camera at 10 Hz on an NVIDIA GPU, and on
  the CPU of the 28-core test host. ROS nodes receive fewer frames than that:
  `apriltag_node` processed about 1 to 2 Hz on the GPU, because the 900 KB
  images get dropped on their way between processes. Detection still works,
  only less often. Lidar worlds need no rendering at all.
- **apriltag_ros memory.** `apriltag_node` with the course's Custom48h12 family
  uses about 4.6 GB of RAM (measured in this image). Give Docker at least 8 GB
  when you run the AprilTag pipeline.
- **Ideal base.** PWM calibration, the wheel PID and gyrodometry are not simulated.
  The wheels track the commanded speed through a first-order lag, and
  `/motor_pwm_cmd` maps linearly to wheel speed.
- **Firmware tasks** such as motor calibration and flashing the Pico have no sim
  equivalent. Do them on the robot.
- **Lidar beam time order** (`beam_time_order`, default `reverse`) follows the
  sllidar driver source and is still to be confirmed on a real robot. It only
  matters while the robot turns.
- Open items from DESIGN.md section 11: the official lab maze dimensions and
  real camera intrinsics.

## Troubleshooting

- **No topics from the host.** By design the container sets
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so ROS traffic stays inside it. Use
  Foxglove, or open more shells with `docker compose exec sim bash`.
- **Foxglove cannot connect.** Check that `foxglove_bridge` is running and that
  nothing else on the host uses port 8765. Only one of the `sim`, `sim-x11`,
  `sim-gpu`, `sim-gpu-x11` and `vnc` services can run at a time.
- **No `/scan` or `/odom`.** Look for errors from `gz_server` and `spawn_mbot` in
  the launch output. `ros2 topic hz /sim/ground_truth` should show about 200 Hz once
  the robot is spawned. Gazebo command line tools only see the simulation with
  the same `GZ_IP` as the launch (the image sets `GZ_IP=127.0.0.1`).
- **The robot moves slower than commanded or the sim lags.** Gazebo should run at
  real-time factor 1 (`gz topic -e -t /world/maze1/stats -n 1`). The camera is the most
  expensive part: keep `camera:=false` unless you need it, or use a GPU service
  (see the NVIDIA GPU item below).
- **`gui:=true` / `rviz:=true` on a Linux desktop.** Run the `sim-x11` service
  instead of `sim` (same container plus your X display), then launch as usual:
  ```bash
  docker compose down
  docker compose --profile x11 up -d sim-x11
  docker compose exec sim-x11 bash
  ```
- **NVIDIA GPU on Linux.** Install the
  [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
  once, then use `sim-gpu` (no windows) or `sim-gpu-x11` (windows on your
  desktop, like `sim-x11`). The image is the same, only the container differs:
  ```bash
  docker compose down
  docker compose --profile gpu-x11 up -d sim-gpu-x11
  docker compose exec sim-gpu-x11 bash
  ```
  Gazebo, the camera and RViz then render on the GPU. On an RTX 4090 the sim
  keeps a real-time factor of 1.0 with the Gazebo window, RViz and the camera
  open, and Gazebo renders the camera at the full 10 Hz (see Known gaps for
  the rate ROS nodes receive).
- **Gazebo window, RViz and rqt on a Linux desktop.** With `sim` running, open
  windows from the `gui` service, which shares the network and IPC of `sim`:
  ```bash
  docker compose --profile gui run --rm gui
  docker compose --profile gui run --rm gui rviz2 -d /opt/mbot_ws/install/share/mbot_sim_gazebo/rviz/sim.rviz
  ```
  The first command opens the Gazebo window. Rendering runs on the CPU. The
  image limits its render threads (`LP_NUM_THREADS`, a quarter of the cores)
  so the sim keeps real time, but on a small laptop close windows you do not
  need. A `sim` container created before this service existed
  must be recreated once (`docker compose up -d sim`).
- **GUI on macOS or Windows.** Use Foxglove, or the optional noVNC desktop:
  `docker compose --profile vnc build vnc`, `docker compose --profile vnc up -d vnc`,
  then open `http://localhost:6080/vnc.html` and use `docker compose exec vnc bash`.
- **Permission denied in `mbot_ros_labs`.** Rebuild the image with your ids
  (`MBOT_UID`, `MBOT_GID`) as in step 1.
- **Labs repository somewhere else.** Set `MBOT_LABS_DIR=/path/to/mbot_ros_labs`
  before `docker compose up`.
- **Multi-arch image for a class registry.** From the `Codebase` directory:
  `docker buildx build --platform linux/amd64,linux/arm64 -f mbot_sim/docker/Dockerfile -t <registry>/mbot_sim:jazzy --push .`

## Developing the sim

Students get the sim built into the image. To change mbot_sim itself, use the
`sim-dev` service, which also mounts this repository at `/ws/src/mbot_sim`, and
build only what you change in the container (about 25 s for all three
packages):

```bash
docker compose down
docker compose --profile dev up -d sim-dev
docker compose exec sim-dev bash
cd /ws && colcon build --symlink-install --packages-select mbot_sim_gazebo mbot_sim_emulators mbot_sim_tools
```

New shells pick up the overlay in `/ws/install`, which shadows the copy in the
image. With `--symlink-install`, Python, launch, config and RViz files take
effect without another build. C++ changes need the `colcon build` again.
Rebuild the image only for a release, and check the release on that image.

