#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH="$PWD:${PYTHONPATH:-}"
export CITY_SCENARIO_DIR="$PWD/disaster_city/runtime/work_course"
export CITY_WORK_COURSE=1 OPENBLAS_NUM_THREADS=1 CITY_YOLO=0 CITY_BT_WINDOW=0
export ROS_DISTRO="${ROS_DISTRO:-humble}"
case "${1:-sim}" in
    sim) export CITY_MR=0 COURSE_REAL_DDS=0 ;;
    mixed) export CITY_MR=1 COURSE_REAL_DDS=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ;;
    *) echo 'Usage: run_work_course.sh [sim|mixed]' >&2; exit 2 ;;
esac
python3 -m disaster_city.work_course.profile
exec bash scripts/run_disaster_city.sh
