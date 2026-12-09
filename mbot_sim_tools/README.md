# mbot_sim_tools

Checks that the simulated MBot looks like the real one to student code, checks
that a machine can run the sim, and scores poses and maps against ground truth.
The interface itself is specified in [../docs/DESIGN.md](../docs/DESIGN.md), section 4.

| Command | What it does |
|---|---|
| `ros2 run mbot_sim_tools mbot_sim_contract` | Subscribes for 10 s and compares topics, types, QoS, frames, rates, scan fields and TF edges with the real-robot contract. Prints a PASS/FAIL table, exits with 1 on a failure. |
| `ros2 run mbot_sim_tools mbot_sim_contract --bag <bag>` | Runs the same checks on a recorded bag (directory or `.mcap` file). |
| `ros2 run mbot_sim_tools mbot_sim_doctor` | Checks ROS discovery settings, CPUs, memory, the OpenGL renderer, the Gazebo real-time factor and the `/scan` and `/odom` rates, with a fix for every warning. |
| `ros2 run mbot_sim_tools mbot_sim_gt_eval pose --frame odom` | Records `/sim/ground_truth` and the TF `odom -> base_footprint` (or `--frame map`) and reports position and heading errors. `--csv` writes every sample. |
| `ros2 run mbot_sim_tools mbot_sim_gt_eval map my_map.yaml --world maze1` | Compares a `map_saver` map with `/tmp/mbot_sim/maze1/ground_truth.yaml` and reports precision and recall of occupied cells within 2 cm. The map frame is taken to start at the spawn pose, as slam_toolbox's does (`--world-to-map` to change it). |
| `ros2 run mbot_sim_tools mbot_sim_initial_pose` | Start while slam_toolbox runs, then stop SLAM and start a navigation launch with the saved map: sends AMCL the robot's pose on that map, with no clicking. (RViz's 2D Pose Estimate reaches AMCL only when RViz uses the map frame.) `--truth` sends the ground-truth pose, for maps in the world frame. |

## The reference contract

`contract/maze1_contract.yaml` is generated from the real-robot bag
`mbot_ros_labs/mbot_rosbags/maze1` and is not edited by hand:

```bash
ros2 run mbot_sim_tools mbot_sim_extract_contract \
  ../mbot_ros_labs/mbot_rosbags/maze1 -o mbot_sim_tools/contract/maze1_contract.yaml
```

Every bound the checker uses is in the YAML. Rates get a 10 % band around the
measured mean, and scan timing and receive lag bands come from the 1st and 99th
percentiles of the bag plus a small margin (constants at the top of
`extract_contract.py`). Topics and TF edges from AMCL, map_server, SLAM and
teleop (`/amcl_pose`, `/map`, `/initialpose`, `/cmd_vel`, `map -> odom`) are not
part of the contract.

A second publisher of `odom -> base_footprint` (for example a bridged Gazebo
DiffDrive TF) is detected from its effect: stamps that go back or repeat, or an
edge rate above the band. rclpy does not expose the sender of a message.

## Tests

```bash
cd mbot_sim_tools && python3 -m pytest test
```

`test/test_bags.py` also regenerates the contract and checks both real-robot
bags. It looks for `mbot_ros_labs` next to `mbot_sim`, or in `MBOT_ROSBAGS_DIR`.
