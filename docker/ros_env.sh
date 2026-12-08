# Sourced by the entrypoint and by interactive shells: ROS 2 Jazzy, the MBot
# workspace in /opt/mbot_ws and, once built, the student overlay in /ws.
source /opt/ros/jazzy/setup.bash
source /opt/mbot_ws/install/setup.bash
if [ -f /ws/install/setup.bash ]; then
  source /ws/install/setup.bash
fi
