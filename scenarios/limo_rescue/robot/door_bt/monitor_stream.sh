#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source ~/wego_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1
exec /usr/bin/python3 -su "$HOME/door_bt/monitor_stream.py"
