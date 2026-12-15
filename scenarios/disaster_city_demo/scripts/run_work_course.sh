#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
# The ZIP checkout is usable without installing the project's Python packages.
export PYTHONPATH="$PWD:$PWD/../../simulation/webots_ros2_limo:$PWD/../..:${PYTHONPATH:-}"
export CITY_SCENARIO_DIR="$PWD/disaster_city/runtime/work_course"
export CITY_WORK_COURSE=1 OPENBLAS_NUM_THREADS=1 CITY_YOLO=0 CITY_BT_WINDOW=0
export ROS_DISTRO="${ROS_DISTRO:-humble}"
case "${1:-sim}" in
    sim)
        export CITY_MR=0 COURSE_REAL_DDS=0
        # Optional native Humble TF fix, isolated from the system installation.
        if [ "$ROS_DISTRO" = humble ] && [ -f "$PWD/disaster_city/runtime/native_tf2/setup.bash" ]; then
            export CITY_ROS_OVERLAY="${CITY_ROS_OVERLAY:-$PWD/disaster_city/runtime/native_tf2/setup.bash}"
            printf 'ROS overlay: %s\n' "$CITY_ROS_OVERLAY"
        fi
        ;;
    mixed) export CITY_MR=1 COURSE_REAL_DDS=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ;;
    *) echo 'Usage: run_work_course.sh [sim|mixed]' >&2; exit 2 ;;
esac
python3 -m disaster_city.work_course.profile
exec bash scripts/run_disaster_city.sh
