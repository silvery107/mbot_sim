#!/bin/bash
# Container entrypoint: set up the ROS environment, then run the command.
source /usr/local/share/mbot/ros_env.sh
exec "$@"
