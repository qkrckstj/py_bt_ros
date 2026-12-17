#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
export COURSE_PHASE2=1 COURSE_MERGE=0 COURSE_THIRD=0
case "${1:-sim}" in
    paired3) export COURSE_MERGE=1 COURSE_THIRD=1; set -- paired ;;
    sim3) export COURSE_MERGE=1 COURSE_THIRD=1; set -- sim ;;
    sim|paired) export COURSE_MERGE=1 ;;
esac
export ROS_DISTRO="${ROS_DISTRO:-humble}"
exec bash scripts/run_work_course.sh "$@"
