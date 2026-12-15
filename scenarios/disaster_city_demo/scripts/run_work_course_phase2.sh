#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
export COURSE_PHASE2=1
export ROS_DISTRO="${ROS_DISTRO:-humble}"
exec bash scripts/run_work_course.sh "$@"
