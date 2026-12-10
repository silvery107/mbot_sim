# mbot_sim status (version 0.1.0)

A development simulator for the ROB550 Botlab. Students write ROS code
against the sim on their laptops, and the same code runs unchanged on the
real MBot. Checkpoint deliverables still come from the real robot.

## Scope

| Botlab task | In the sim |
|---|---|
| 1.1 to 1.3 (wheel calibration, PID, gyrodometry) | No, these stay on the real robot (ideal base) |
| 1.4 RTR controller, square and maze paths | Yes |
| 2.1 odometry mapping with deskew, 2.2 MCL, 2.3 SLAM | Yes, the lidar has real motion distortion |
| 3.1 A*, 3.2 frontier exploration, 3.3 localization from an unknown start | Yes |
| 4 camera and AprilTag pipeline | Yes, with ideal images (no lens distortion) |
| Forklift and gripper | No |

No course repository was changed. The sim replaces only the three robot
drivers (firmware, lidar driver, camera driver) and reuses the rest of
`mbot_ros2_ws`. The design and the interface contract are in
[docs/DESIGN.md](docs/DESIGN.md).

## Verified

All results below come from one Linux x86_64 host (Ubuntu 22.04, Docker,
ROS 2 Jazzy and Gazebo Harmonic inside the image). Rendering ran on the
CPU unless noted, because the host has no NVIDIA Container Toolkit.

- **Interface contract.** 49 of 49 checks pass against the contract taken
  from the real-robot `maze1` bag: topic names, types, QoS, frame ids,
  rates and scan timing. Rates in the sim: `/scan` 10.5 Hz, `/odom`
  23.6 Hz, `/imu` 94.5 Hz. Lidar beams with no return: 6.6 % (real robot
  about 7 %).
- **Selftest.** `mbot_sim_selftest` passes on `maze1`, `maze2` and
  `grid_maze_example`, also on repeat runs. Odometry against ground truth:
  0.6 % error driving straight and 0.8 % spinning in place, which matches
  the 1 % wheel geometry error the sim adds on purpose.
- **Real time.** The sim runs at a real-time factor of 1.0 headless, and
  also with the Gazebo window, RViz and the camera open on CPU rendering,
  on a 1920 x 1080 and on a 5120 x 2880 screen. This needs the limit on
  software render threads in `docker/ros_env.sh`: without it the two
  windows took 20 of the 28 cores and the factor fell to 0.3 to 0.5 on
  the 5K screen. The lab look (shadows, terrazzo floor, chassis mesh in
  the Gazebo window) keeps the factor at 0.99 to 1.0 with both windows
  and the camera on a 2560 x 1440 screen.
- **GPU rendering.** Tested on an RTX 4090 (driver 580) with the host
  driver mounted into the container by hand, since the toolkit is
  missing. Gazebo renders on the NVIDIA EGL device without windows and
  through GLX with windows. With the Gazebo window, RViz and the camera
  open, the real-time factor stays at 1.0 and Gazebo renders the camera
  at 10.0 Hz.
- **SLAM.** `slam_toolbox` on `maze1`: 90 % of the occupied map cells lie
  within 2 cm of a true wall.
- **AprilTag.** Tag 1 detected 0.42 m away with a 0.44 cm position error.
  The nested small tag is detected too.
- **Demo script.** Every step of `docs/DEMO.md` was run with both windows
  rendered and checked on screenshots and data: teleop, the course's
  exploration launch, AMCL and Nav2 on the saved map, and the AprilTag
  pipeline with the detected tag outlined on the camera image. Odometry
  at each scan stamp matches ground truth within 0.02 deg while turning
  at 1.5 rad/s, wheels do not slip when spinning (0.01 deg after
  1362 deg), and the robot never touched a wall during exploration.
- **Lab code.** `mapping_node`, `controller_node` and `square_publisher`
  from `mbot_ros_labs` connect and run against the sim.
- **Unit and integration tests.** `colcon test` in the image runs
  237 tests and none fail. The 3 tests that read the course bags skip
  when `mbot_ros_labs` is not in the workspace.

## Not verified yet

- macOS (Apple Silicon). The arm64 image has never been built.
- Windows with WSL2.
- The `sim-gpu` and `sim-gpu-x11` services through the NVIDIA Container
  Toolkit, which is not installed on the test host. GPU rendering itself
  works (see above).
- The `vnc` service.
- Full checkpoint runs with a reference solution (square path accuracy,
  MCL, A*, exploration, global localization). No solution branch was
  available, so only the connections above were checked.
- Running without Docker on a native Ubuntu 24.04 and Jazzy install.

## Known issues

- ROS nodes receive far fewer camera frames than Gazebo renders. On the
  GPU Gazebo renders 10 Hz, but `apriltag_node` processed only 1.2 to
  2.1 Hz with the default Fast DDS settings (CPU rendering also reaches
  10 Hz with the render thread limit, and ROS receives less). `FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA`
  raised it to 2.8 to 5.0 Hz in a short test but is not adopted. The
  cause between Gazebo and the first ROS subscriber is not found yet.
- `apriltag_node` with the Custom48h12 family uses about 4.6 GB of RAM.
  This comes from apriltag_ros itself, so it also affects the Pi on the
  real robot.
- The course's exploration launch (`slam_exploration_launch.py`) often
  tears the map in `grid_maze_example`: walls doubled or rotated. With
  lidar motion distortion on (the default) 1 of 7 runs gave a clean map,
  with `distortion:=false` about 1 in 2. The sim's inputs check out (see
  Demo script above). slam_toolbox with the course settings processes a
  scan only every 0.5 s while Nav2 turns the robot at 1.0 to 1.5 rad/s, and
  smeared scans make it worse because it does not deskew. The real robot
  sees the same smear, so the starter exploration stack may also tear
  maps there. Lowering the turn rate at run time did not help.

## Needs the course staff or a real robot

- Confirm the lidar beam time order (`beam_time_order`) on a real robot by
  spinning in place next to a corner. It only matters while the robot
  turns.
- The physical maze panel dimensions and the Checkpoint 1 and competition
  layouts. The current mazes are traced from the course SLAM maps.
- A real camera calibration (`ost.yaml`) for the sim intrinsics.
- A license for this repository (the packages say "TODO" for now).
- Where the repository lives for students (GitHub or the course GitLab),
  and whether the image is built by students or published to a registry.
