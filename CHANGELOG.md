# Changelog

## Unreleased

- The Gazebo window draws the wheels and the lidar black, as on the robot.
  The chassis copy is rebuilt when its colors change.

## 0.2.0 (2026-12-17)

Handover release for the course staff ([docs/HANDOVER.md](docs/HANDOVER.md)).

Performance, measured with `mbot_sim_bench` on 8 cores and 12 GB:

- The headless sim can run 21.7 times faster than real time (4.9 before).
- With the camera, the Gazebo window, RViz, the course's exploration stack
  and the AprilTag pipeline the sim holds real time (0.63 before) and uses
  4.1 cores (5.9 before).
- Physics steps at 5 ms. Shadows are off unless `shadows:=true`. The camera
  renders without multisampling. RViz redraws at 15 FPS. The Gazebo window
  draws a 28k-triangle copy of the chassis mesh (`mesh_simplify`).

Tools:

- `mbot_sim_bench` measures the real-time factor and the CPU use per process
  group of a running sim.
- `mbot_sim_doctor` checks every stage of the camera pipeline, and treats
  software rendering as a note rather than a warning.
- `docker/ci.sh` builds the image and runs every package test.

Look and demo:

- Worlds look like the lab maze: terrazzo floor, yellow walls, blue posts.
- Detected AprilTags are outlined in green on the RViz camera image, with
  their axes and id (`tag_markers`).
- Gazebo and RViz windows open side by side, fitted to the world. The
  software render threads are limited so the windows do not starve the sim.
- [docs/DEMO.md](docs/DEMO.md): a 4-scene demo for the teaching team.
- `mbot_sim_initial_pose` hands the robot's pose on the SLAM map over to AMCL.
- Odometry and IMU rates match the robot (23.6 Hz and 94.5 Hz).

Repository:

- MIT license.
- Compose services `sim`, `sim-x11`, `sim-gpu-x11`, `sim-dev` and `vnc`.
  `sim-gpu` and `gui` are gone.
- Code style checks in `mbot_sim_gazebo`, and a test that keeps the docs in
  line with `compose.yaml`.

## 0.1.0 (2026-12-08)

First version for instructor review: driver emulators for the base, the
lidar and the camera, world builder, URDF injection, AprilTag pipeline,
interface contract check, selftest and Docker image.
