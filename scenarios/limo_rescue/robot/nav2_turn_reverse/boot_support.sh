#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source "$HOME/wego_ws/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
exec /usr/bin/python3 -s "$HOME/nav2_turn_reverse/bt_support.py" "$@"
