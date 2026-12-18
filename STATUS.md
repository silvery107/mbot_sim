# mbot_sim status (version 0.2.0)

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
Performance was measured with `mbot_sim_bench` in a container limited to
8 E-cores of an i7-14700K and 12 GB of memory, as a stand-in for a student
laptop with 8 cores and 16 GB.

- **Interface contract.** 49 of 49 checks pass against the contract taken
  from the real-robot `maze1` bag: topic names, types, QoS, frame ids,
  rates and scan timing. Rates in the sim: `/scan` 10.5 Hz, `/odom`
  23.6 Hz, `/imu` 94.5 Hz. Lidar beams with no return: 6.6 % (real robot
  about 7 %).
- **Selftest.** `mbot_sim_selftest` passes on `maze1`, `maze2` and
  `grid_maze_example`, also on repeat runs. Odometry against ground truth:
  0.6 % error driving straight and 0.8 % spinning in place, which matches
  the 1 % wheel geometry error the sim adds on purpose.
- **Real time on 8 cores.** Without camera and windows, and with the
  real-time lock lifted for the measurement, the sim runs 21.7 times
  faster than real time (4.9 before version 0.2.0, target 10). With the
  camera, the Gazebo window, RViz, the course's exploration stack and the
  AprilTag pipeline on a 1920 x 1080 screen, the real-time factor is
  1.0000 (0.63 before), the processes use 4.1 cores (5.9 before), and
  with the lock lifted the same load runs 3.9 times faster than real
  time. What made the difference: a 5 ms physics step, no shadows unless
  `shadows:=true`, no multisampling in the camera, RViz at 15 FPS and a
  28k-triangle copy of the chassis mesh in the Gazebo window. The limit
  on software render threads in `docker/ros_env.sh` matters as well:
  without it the two windows took 20 of 28 cores on a 5K screen.
- **GPU rendering.** Tested on an RTX 4090 (driver 580) with the host
  driver mounted into the container by hand, since the toolkit is
  missing. Gazebo renders on the NVIDIA EGL device without windows and
  through GLX with windows. With the Gazebo window, RViz and the camera
  open, the real-time factor stays at 1.0 and Gazebo renders the camera
  at 10.0 Hz.
- **SLAM.** `slam_toolbox` on `maze1`: 90 % of the occupied map cells lie
  within 2 cm of a true wall.
- **AprilTag.** Tag 1 is detected in every frame from 0.3 to 1.1 m in front
  of it, with a distance error under 0.7 cm, and not at 1.4 m. The nested
  small tag is detected too. With only the camera running, the camera and
  the detections run at 9.5 to 9.8 Hz. Under the full load above, while the
  robot explores, the camera keeps 9.5 to 10 Hz and rectification and
  detection run at 8.2 to 8.6 Hz (`mbot_sim_doctor`): image_proc drops
  frames when the CPU is busy. Fast DDS's large-data transport did not
  change that.
- **Demo script.** Every step of `docs/DEMO.md` was run with both windows
  rendered and checked on screenshots and data: teleop, the course's
  exploration launch, AMCL and Nav2 on the saved map, and the AprilTag
  pipeline with the detected tag outlined on the camera image. Odometry
  at each scan stamp matches ground truth within 0.02 deg while turning
  at 1.5 rad/s, wheels do not slip when spinning (0.01 deg after
  1362 deg), and the robot never touched a wall during exploration. For
  version 0.2.0 the four scenes ran again on the release image in the
  8-core container: the explorer finished on its own, both Nav2 goals
  succeeded, and tag 1 was outlined on the camera image.
- **Lab code.** `mapping_node`, `controller_node` and `square_publisher`
  from `mbot_ros_labs` connect and run against the sim.
- **Unit and integration tests.** `docker/ci.sh` builds the image and
  runs `colcon test`: 287 tests and none fail. The 3 tests that read the
  course bags skip when `mbot_ros_labs` is not in the workspace.

## Not verified yet

- macOS (Apple Silicon) and Windows with WSL2. Deferred, see Planned
  below.
- The `sim-gpu-x11` service through the NVIDIA Container Toolkit, which is
  not installed on the test host. GPU rendering itself works (see above).
- The `vnc` service.
- Full checkpoint runs with a reference solution (square path accuracy,
  MCL, A*, exploration, global localization). No solution branch was
  available, so only the connections above were checked.
- Running without Docker on a native Ubuntu 24.04 and Jazzy install.

## Planned

- macOS and Windows checks, deferred for now. Build the image natively
  on an Apple Silicon Mac (the arm64 image has never been built). On
  both systems run `mbot_sim_doctor`, open the Gazebo and RViz windows
  through the `vnc` service (on Windows also try `sim-x11` through
  WSLg), and run the AprilTag pipeline within the Docker memory limit.

## Known issues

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
- Moving the repository from GitHub (silvery107/mbot_sim) to the course
  GitLab, and whether students build the image or pull it from a registry
  (see [docs/HANDOVER.md](docs/HANDOVER.md)).
