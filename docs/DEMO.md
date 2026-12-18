# mbot_sim demo for the teaching meeting

A live demo of the simulated Botlab, in Gazebo and RViz. The main message:
the course's own code and commands run on the sim as on the real MBot.

## Run of show

| Scene | What the audience sees | Course link |
|---|---|---|
| 1. Drive the robot | Gazebo maze, the lidar scan and the camera image in RViz, keyboard teleop | Ckpt 1.4, Ckpt 2.1 |
| 2. Autonomous mapping | SLAM and the frontier explorer map the maze on their own | Ckpt 2.3, Ckpt 3.2, Event 2 Level 1 |
| 3. Localize and navigate | AMCL particles on the saved map, Nav2 drives to a goal clicked in RViz | Ckpt 2.2, Ckpt 3.1, Event 1 |
| 4. AprilTags | Nav2 drives up to a tag, the detected tag is outlined in green on the camera image | Ckpt 4, Event 2 Level 2, Event 3 |

Scenes 2 and 3 run the course's `mbot_navigation` launch files (slam_toolbox,
the starter frontier explorer, AMCL and Nav2 with the course parameters),
unchanged.

The demo uses three terminal tabs: T1 sim, T2 stack, T3 tools. Open each tab
the first time it is needed, in the `Codebase` folder (the one that holds
`mbot_ros2_ws`, `mbot_ros_labs` and `mbot_sim`).

## Scene 1. Drive the robot

**T1 sim** (new tab). On the host:
```bash
cd mbot_sim/docker
docker compose down
docker compose --profile x11 up -d sim-x11
docker compose exec sim-x11 bash
```
In the container:
```bash
ros2 launch mbot_sim_gazebo sim_bringup.launch.py world:=grid_maze_example camera:=true gui:=true rviz:=true distortion:=false
```
Gazebo opens on the left half of the screen. RViz opens on the right half,
with the robot's camera image on its left and the lidar scan and the robot on
its right. T1 keeps running until the end of the demo.

> On the robot you start `mbot_bringup.launch.py`. Here you start this one
> instead, and that is the only command that differs. The sim replaces only
> the three drivers (Pico firmware, RPLidar driver, camera driver) and
> publishes the robot's topics, frames and rates. Everything else, including
> the students' mbot_ros_labs, runs unmodified.

**T2 stack** (new tab). On the host:
```bash
cd mbot_sim/docker
docker compose exec sim-x11 bash
```
In the container:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Press `z` six times first (about 0.27 m/s, easier to steer in a small
maze). Each key press drives for about one second, so hold a key to keep
moving: forward (`i`), turn (`j`, `l`), stop (`k`).

> The scan in RViz comes from the lidar emulator, with the RPLidar A1's 1080
> beams and its timing. By default every beam is measured at its own time
> during the 0.1 s sweep, so a turning robot gets smeared scans, as on the
> real robot, and student deskewing (Checkpoint 2.1) has a real effect.
> `distortion:=false` gives the scans a perfect deskew would produce. The
> demo assumes Checkpoint 2.1 is done, because the course's slam_toolbox
> does not deskew. The camera image is rendered by Gazebo and published on
> the robot's camera topics.

## Scene 2. Autonomous mapping

**T2**: Ctrl-C, then:
```bash
ros2 launch mbot_navigation slam_exploration_launch.py
```
The robot starts driving on its own.

In RViz, switch to the map frame so the map stays still while the robot
moves: **File > Open Config**, double-click `sim_camera_map.rviz` (the dialog
starts in the right folder), and click **Discard** when RViz asks to save
changes. The map grows in RViz as the robot explores.

> This is the course's exploration launch: slam_toolbox builds the map, the
> starter frontier explorer picks the next unknown area and Nav2 drives
> there. Students replace the explorer in Checkpoint 3.2. Event 2 Level 1
> asks for exactly this: explore and map the arena.

The starter explorer stops by itself when it finds no frontier it likes, and
T2 prints "Exploration complete" or "No frontiers with sufficient distance".
Leave T2 running: SLAM must still run for the next two commands.

The map is not always clean: in the dry runs about half of the explorations
tore it (walls doubled or rotated), with the course's slam_toolbox settings in
this small maze of identical cells. If that happens, run the Scene 2 command
again, or go on with the ground-truth map (see "If something goes wrong").

**T3 tools** (new tab). On the host:
```bash
cd mbot_sim/docker
docker compose exec sim-x11 bash
```
In the container, save the map:
```bash
mkdir -p /tmp/demo
ros2 run nav2_map_server map_saver_cli -f /tmp/demo/maze
```
Then start the hand-over of the robot pose to AMCL. It waits for the
navigation launch of Scene 3:
```bash
ros2 run mbot_sim_tools mbot_sim_initial_pose
```

## Scene 3. Localize and navigate

**T2**: Ctrl-C, then:
```bash
ros2 launch mbot_navigation navigation_launch.py map_name:=/tmp/demo/maze
```
T3 prints "AMCL is localizing". RViz shows the saved map and the AMCL
particles around the robot.

> AMCL is the particle filter students write in Checkpoint 2.2. It needs a
> starting pose: on the robot you click 2D Pose Estimate, here the sim tool
> hands over the pose that SLAM ended with.

In RViz, click **2D Goal Pose**, then press on free space in the map and
drag in the heading you want. Nav2 plans a path (the green line) and the
robot drives there, in Gazebo and in RViz at the same time. Repeat with other
goals as you like.

> The planner and controller are the course's Nav2 setup. Students replace
> them with their own A* and controller in Checkpoint 3.1, and Event 1 scores
> how precisely the robot stops.

## Scene 4. AprilTags

T1 and T2 keep running.

**T3**:
```bash
ros2 launch mbot_sim_gazebo sim_apriltag.launch.py
```

In RViz, click **2D Goal Pose** about 0.4 m in front of the tag on the east
wall (the right edge of the maze, level with the start) and drag the arrow
toward the wall. When the robot stops, the tag fills the middle of the
camera image, outlined in green on its detected border, with its axes and
the label `ID:1`. The 3D view shows the same marker on the wall.

> The AprilTag nodes are the ones from mbot_vision's apriltag.launch.py
> with the course's Custom48h12 config, minus the camera driver. With the
> course's `decimate: 4` setting the tag is detected from about 1.1 m
> straight on. Event 2 Level 2 asks to bring each tag within 50 cm of the
> camera. Event 3 needs the forklift, which is not simulated, but driving to
> the crates and reading their tags is.

When done, Ctrl-C in every tab. To remove the container, run
`docker compose down` on the host in `mbot_sim/docker`.

## If something goes wrong

| Problem | Fix |
|---|---|
| `docker compose up` starts building the image | The image is missing. Stop it and build the image once with `MBOT_UID=$(id -u) MBOT_GID=$(id -g) docker compose build sim`. |
| The windows open on the wrong monitor | They open on the primary monitor. Drag them over, or make the shared monitor the primary one in the display settings before Scene 1. |
| Gazebo window black or very slow | Close it. The sim keeps running and RViz shows everything. |
| The map is torn or too poor | Ctrl-C T2 and run the Scene 2 command again. Or skip to Scene 3 with the ground-truth map: T3 `ros2 run mbot_sim_tools mbot_sim_initial_pose --truth`, then T2 Ctrl-C and `ros2 launch mbot_navigation navigation_launch.py map_name:=/tmp/mbot_sim/grid_maze_example/ground_truth`. |
| T3 prints "no TF map -> odom" | SLAM was already stopped. Run the Scene 2 command in T2 again, then `mbot_sim_initial_pose` in T3, then Scene 3. |
| RViz shows no map in Scene 3 | Check that T3 printed "AMCL is localizing". |
| A goal fails | Click a closer goal in free space. |
| No green outline on the camera image | Drive closer (about 0.4 m) with the tag in the middle of the image, and check that T3 runs `sim_apriltag.launch.py`. |
| A launch hangs after Ctrl-C | Press Ctrl-C again and wait a few seconds before relaunching. |
