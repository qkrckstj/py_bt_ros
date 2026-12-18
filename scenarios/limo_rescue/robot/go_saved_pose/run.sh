#!/bin/bash
set -e
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source ~/wego_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /usr/bin/python3 -su go.py "$@"
