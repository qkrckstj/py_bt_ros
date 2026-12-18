#!/bin/bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYGAME_HIDE_SUPPORT_PROMPT=1
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
export QT_QPA_PLATFORM=xcb SDL_VIDEODRIVER=x11
exec /usr/bin/python3 -u watch.py
