# mbot_sim handover

For the course staff who take over mbot_sim. It explains what the simulator
is, how to build, test and release it, what to do each semester, and what is
still open. Students only need the [README](../README.md).

## What it is

mbot_sim is a development simulator for the ROB 550 Botlab. Students write
their ROS code against it on their own laptops, and the same code runs
unchanged on the real MBot. Checkpoint deliverables still come from the real
robot.

It replaces only the three robot drivers (Pico firmware, lidar driver,
camera driver) with emulators that publish the same topics, types, QoS,
frames and rates as the robot. Everything above them is the course's own
code from `mbot_ros2_ws` and `mbot_ros_labs`, started with the course's own
commands. [STATUS.md](../STATUS.md) lists what was verified and what was not,
[DESIGN.md](DESIGN.md) holds the design and the interface contract, and
[DEMO.md](DEMO.md) is a 4-scene demo for the teaching team.

## Decisions to keep

- **Same code, same commands.** Student code must run unchanged on the real
  robot. The only command that differs is the bringup
  (`sim_bringup.launch.py` instead of `mbot_bringup.launch.py`).
- **Wall clock, no `/clock`.** The lab code uses wall timers and a fixed
  `dt`, so the sim runs at real time and stamps everything with the wall
  clock. This only works while the sim keeps up with real time, which is
  why performance matters (see Benchmark below).
- **Ideal base.** Checkpoints 1.1 to 1.3 (wheel calibration, PID,
  gyrodometry) stay on the real robot. Forklift and gripper are not
  simulated.
- **Course repositories are not modified.** All sim code lives here.
  Only `mbot_ros_labs` may change, and the sim does not need any change
  there.
- **Delivered through Docker.** One image (`mbot_sim:jazzy`) for Linux,
  macOS and Windows. Rendering runs on the CPU unless the `sim-gpu-x11`
  service is used.
- **Fast defaults.** Shadows are off (`shadows:=true` turns them on) and the
  Gazebo window draws a 28k-triangle copy of the chassis mesh. With these
  the full setup holds real time on 8 cores.

## Build, run and test

The commands run from `mbot_sim/docker`, with `mbot_ros2_ws` and
`mbot_ros_labs` cloned next to `mbot_sim` (see the README).

```bash
MBOT_UID=$(id -u) MBOT_GID=$(id -g) docker compose build
docker compose --profile x11 up -d sim-x11
docker compose exec sim-x11 bash
```

Inside the container, the sim in one shell and the checks in another:

```bash
ros2 launch mbot_sim_gazebo sim_bringup.launch.py world:=grid_maze_example camera:=true gui:=true rviz:=true
ros2 run mbot_sim_tools mbot_sim_doctor
ros2 run mbot_sim_tools mbot_sim_selftest --world grid_maze_example
ros2 run mbot_sim_tools mbot_sim_contract
```

- `mbot_sim_doctor` checks the machine and a running sim: CPUs, memory,
  OpenGL, the real-time factor, the `/scan` and `/odom` rates and each stage
  of the camera pipeline.
- `mbot_sim_selftest` drives the robot and compares odometry and scans with
  Gazebo ground truth.
- `mbot_sim_contract` checks topics, types, QoS, frames and rates against
  the contract taken from the real robot's `maze1` bag (49 checks).

All unit and integration tests, from a fresh build of the image:

```bash
./ci.sh
```

It builds the image as `mbot_sim:ci`, copies this checkout into a container,
runs `colcon build` and `colcon test` and exits with 0 only when no test
fails. Three tests that read the course bags skip unless `mbot_ros_labs` is
in the workspace.

### Changing the sim

Use the `sim-dev` service: it mounts this repository at `/ws/src/mbot_sim`,
so changes need no image rebuild.

```bash
docker compose --profile dev up -d sim-dev
docker compose exec sim-dev bash
```

```bash
cd /ws && colcon build --symlink-install --packages-select mbot_sim_gazebo mbot_sim_emulators mbot_sim_tools
```

Python, launch and RViz files then take effect in a new shell. C++ changes
and new Python modules need the `colcon build` again. The sim was developed
test-first: write the test, see it fail, then change the code until it
passes.

## Benchmark

The sim must not run slower than the wall clock. `mbot_sim_bench` measures
it on a running sim, from Gazebo's own clocks, and prints the CPU use per
process group:

- `mbot_sim_bench headless`: sim without camera and windows. It lifts the
  real-time lock for the measurement and needs at least 10 times real time.
  Drive the robot meanwhile (teleop, or a `ros2 topic pub` on `/cmd_vel`).
- `mbot_sim_bench full`: camera, both windows, the course's exploration
  stack and the AprilTag pipeline. The lock stays on and the real-time
  factor must be at least 0.999. `--unlock` reports the headroom instead.

To stand in for a student laptop (8 cores, 16 GB), limit a container to 8
cores of your machine and 12 GB, and give it a virtual 1920 x 1080 screen.
Pick 8 cores that are not hyperthread siblings (`lscpu -e`): on the
i7-14700K test host, 16-23 are E-cores.

```bash
Xvfb :98 -screen 0 1920x1080x24 -ac -nolisten tcp &
docker run -d --name mbotbench --init --cpuset-cpus 16-23 --memory 12g --memory-swap 12g --shm-size 2g -e DISPLAY=:98 -v /tmp/.X11-unix:/tmp/.X11-unix mbot_sim:jazzy sleep infinity
```

Full scenario, in three shells (`docker exec -it mbotbench bash`):

```bash
ros2 launch mbot_sim_gazebo sim_bringup.launch.py world:=grid_maze_example camera:=true gui:=true rviz:=true
```

```bash
ros2 launch mbot_navigation slam_exploration_launch.py
```

```bash
ros2 launch mbot_sim_gazebo sim_apriltag.launch.py
```

Wait about a minute, then run `ros2 run mbot_sim_tools mbot_sim_bench full`
in a fourth shell. Remove the container with `docker rm -f mbotbench` and
stop the Xvfb job when done.

Results for version 0.2.0 on that host:

| Scenario | Result | CPU in use |
|---|---|---|
| headless, lock lifted | 21.7 times real time | 2.0 cores |
| full, locked | real-time factor 1.0000 | 4.1 cores |
| full, lock lifted | 3.9 times real time | 5.7 cores |

Before 0.2.0 the same host gave 4.9 times (headless) and 0.63 (full).

## Releasing a new image

1. Run `./ci.sh` and the benchmark above.
2. Add the version to [CHANGELOG.md](../CHANGELOG.md) and STATUS.md, then tag
   it (`git tag v0.3.0`).
3. Build the image students use. They can build it themselves with
   `docker compose build` (about 6 GB), or the course can push one for
   amd64 and arm64 to a registry, from the directory that holds
   `mbot_ros2_ws` and `mbot_sim`:

```bash
docker buildx build --platform linux/amd64,linux/arm64 -f mbot_sim/docker/Dockerfile -t <registry>/mbot_sim:jazzy --push .
```

The arm64 image (Apple Silicon) has never been built. Building it on a Mac
is much faster than through QEMU.

## Moving the repository to the course GitLab

The repository lives on GitHub (silvery107/mbot_sim, private). To move it
with its full history and tags:

```bash
git clone --mirror git@github.com:silvery107/mbot_sim.git
cd mbot_sim.git
git push --mirror <new GitLab URL>
```

Then change the `git clone` line for mbot_sim in the README. A GitLab job
for `ci.sh` needs a runner that can run Docker, and the course workspace
next to the checkout:

```yaml
test:
  script:
    - git clone <course GitLab>/mbot_ros2_ws.git ../mbot_ros2_ws
    - mbot_sim/docker/ci.sh
```

Adjust the paths to where the runner checks out the repository: `ci.sh`
expects `mbot_ros2_ws` next to the `mbot_sim` directory. This job has not
been run yet.

## Each semester

- Update the course repository URLs in the README (they point to the
  `rob550-f25` group) and rebuild the image against the new `mbot_ros2_ws`.
- Run `./ci.sh`, `mbot_sim_contract` and the DEMO.md scenes. If the course
  changed topics, QoS or rates, extract a new contract from a fresh robot
  bag (`mbot_sim_extract_contract`).
- Smoke-test on a Mac (Apple Silicon) and on Windows with WSL2. This has
  never been done (STATUS.md, Planned).
- On a real robot: confirm the lidar beam time order (`beam_time_order`),
  and get a camera calibration (`ost.yaml`) and the maze panel dimensions
  for the sim.

## Known issues

### In the sim

- Without a GPU the Gazebo window costs about 2 cores on its own. On a
  machine with fewer than 8 cores, close it first: the sim keeps running
  and RViz or Foxglove still show everything.
- Under the full load, image_proc rectification passes 8.2 to 8.6 Hz of the
  camera's 9.5 to 10 Hz, so AprilTag detection runs at that rate too. The
  doctor warns only below 8 Hz. Fast DDS's large-data transport
  (`FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA`) did not help.
- RViz draws the robot from mbot_description's 29 MB chassis mesh. Showing
  the lighter copy there saved about 0.25 core on average, but the spread
  between runs was as large as the gain, so it was left out.

### In the course code (not changed, by design)

- **Exploration tears maps.** The course's `slam_exploration_launch.py`
  often builds a doubled or rotated map in `grid_maze_example` (1 clean map
  in 7 runs with lidar distortion on, about 1 in 2 with
  `distortion:=false`). The sim's inputs check out: odometry matches ground
  truth within 0.02 deg at every scan while turning at 1.5 rad/s. The cause
  is in the course settings. `slam_toolbox_online_async.yaml` processes a
  scan at most every 0.5 s (`minimum_time_interval`), while Nav2 turns the
  robot at up to 1.5 rad/s (`v_angular_max`, `max_rotational_vel` in
  `nav2_params.yaml`). So the robot can turn about 0.75 rad between scans,
  and slam_toolbox does not deskew. The real robot sees the same scans,
  so it may tear maps too. Worth trying on the robot: a shorter
  `minimum_time_interval` (0.1 s) or a lower rotation limit (0.5 rad/s).
- **apriltag_node uses about 4.6 GB of memory** with the course's
  Custom48h12 configuration. It comes from apriltag_ros and the tag family,
  so the Pi on the robot pays it too. In the sim, Docker needs at least
  8 GB for the AprilTag pipeline.

## Not done yet

- Full checkpoint runs with a reference solution of the labs (square path
  accuracy, MCL, A*, exploration, global localization). No solution was
  available, so only the connections of the lab nodes were checked.
- Worlds for the Checkpoint 1 maze and the competition, and event tests
  (time, collisions, tags found) that use the sim's ground truth. They need
  the real layouts. `layouts/*.yaml` already supports walls, posts, boxes,
  tags and the spawn pose (DESIGN.md section 6).
- A camera calibration exercise (checkerboard in the sim).
- The `vnc` and `sim-gpu-x11` services were never run on the test host.
