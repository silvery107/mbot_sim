# Sourced by the entrypoint and by interactive shells: ROS 2 Jazzy, the MBot
# workspace in /opt/mbot_ws and, once built, the student overlay in /ws.
source /opt/ros/jazzy/setup.bash
source /opt/mbot_ws/install/setup.bash
if [ -f /ws/install/setup.bash ]; then
  source /ws/install/setup.bash
fi

# Software OpenGL (Mesa llvmpipe) starts one render thread per CPU core. With
# the Gazebo window and RViz open, those threads starve the simulation and the
# real-time factor drops (0.3 to 0.5 measured with both windows on a 5K screen,
# 1.0 with the limit below). A quarter of the cores per window is plenty.
if [ -z "${LP_NUM_THREADS:-}" ]; then
  LP_NUM_THREADS=$(( $(nproc) / 4 ))
  if [ "${LP_NUM_THREADS}" -lt 2 ]; then LP_NUM_THREADS=2; fi
  export LP_NUM_THREADS
fi
