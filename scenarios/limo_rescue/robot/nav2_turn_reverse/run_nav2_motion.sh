#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source "$HOME/wego_ws/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
motion_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec /usr/bin/python3 -s "$motion_dir/nav2_motion.py" "$@"
