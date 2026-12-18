#!/bin/bash
set -e
cd "$HOME/door_bt/rviz_fire"
source /opt/ros/humble/setup.bash
source "$HOME/wego_ws/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
while IFS= read -r entry; do
    case "$entry" in DISPLAY=*|XAUTHORITY=*) export "$entry";; esac
done < <(systemctl --user show-environment)
export QT_QPA_PLATFORM=xcb
exec nice -n 5 /usr/bin/python3 -su watch_local.py "$1"
