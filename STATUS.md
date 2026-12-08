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
CPU because the host has no NVIDIA Container Toolkit.

- **Interface contract.** 49 of 49 checks pass against the contract taken
  from the real-robot `maze1` bag: topic names, types, QoS, frame ids,
  rates and scan timing. Rates in the sim: `/scan` 10.5 Hz, `/odom`
  23.6 Hz, `/imu` 94.5 Hz. Lidar beams with no return: 6.6 % (real robot
  about 7 %).
- **Selftest.** `mbot_sim_selftest` passes on `maze1`, `maze2` and
  `grid_maze_example`, also on repeat runs. Odometry against ground truth:
  0.6 % error driving straight and 0.8 % spinning in place, which matches
  the 1 % wheel geometry error the sim adds on purpose.
- **Real time.** The sim runs at a real-time factor of about 1.0
  headless, and about 0.88 with the Gazebo window open on CPU rendering.
- **SLAM.** `slam_toolbox` on `maze1`: 90 % of the occupied map cells lie
  within 2 cm of a true wall.
- **AprilTag.** Tag 1 detected 0.42 m away with a 0.44 cm position error.
  The nested small tag is detected too.
- **Lab code.** `mapping_node`, `controller_node` and `square_publisher`
  from `mbot_ros_labs` connect and run against the sim.
- **Unit and integration tests.** All 209 tests pass in the image
  (`colcon test`).

## Not verified yet

- macOS (Apple Silicon). The arm64 image has never been built.
- Windows with WSL2.
- The `sim-gpu` (NVIDIA) and `vnc` Docker services.
- Full checkpoint runs with a reference solution (square path accuracy,
  MCL, A*, exploration, global localization). No solution branch was
  available, so only the connections above were checked.
- Running without Docker on a native Ubuntu 24.04 and Jazzy install.

## Known issues

- With `visual:=mesh` the Gazebo window stays black on CPU rendering. The
  chassis mesh has about 480k triangles. The default `visual:=simple`
  works.
- Without a GPU the camera runs at about 6 to 8 Hz instead of 10 Hz.
- `apriltag_node` with the Custom48h12 family uses about 4.6 GB of RAM.
  This comes from apriltag_ros itself, so it also affects the Pi on the
  real robot.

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
