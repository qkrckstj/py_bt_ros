#!/usr/bin/env bash
# Run from the laptop. Stage just the receiver and the doorway reference map.
set -eo pipefail
cd "$(dirname "$0")/../../.."
host=${1:?Usage: bash scripts/run_paired_limo.sh wego@LIMO_IP}
[[ "$host" != -* ]] || exit 2
ssh_options=(-o BatchMode=yes -o StrictHostKeyChecking=yes -o ConnectTimeout=5)
demo=scenarios/disaster_city_demo
tar -cf - "$demo"/scripts/{real_work_course.launch.py,paired_robot.sh} \
    "$demo"/disaster_city/__init__.py \
    "$demo"/disaster_city/work_course/{__init__,gate,door_localization,paired,paired_robot,phase2_preparation,prepare_mixed,profile,sensors}.py \
    simulation/webots_ros2_limo/resource/work_course/map.{yaml,pgm} |
    ssh "${ssh_options[@]}" "$host" 'mkdir -p ~/work_course_pair && tar -xf - -C ~/work_course_pair'
exec ssh -t "${ssh_options[@]}" "$host" 'cd ~/work_course_pair/scenarios/disaster_city_demo && bash scripts/paired_robot.sh bringup'
