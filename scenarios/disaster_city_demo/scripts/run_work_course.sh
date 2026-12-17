#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
# The ZIP checkout is usable without installing the project's Python packages.
export PYTHONPATH="$PWD:$PWD/../../simulation/webots_ros2_limo:$PWD/../..:${PYTHONPATH:-}"
export CITY_SCENARIO_DIR="$PWD/disaster_city/runtime/work_course"
export CITY_WORK_COURSE=1 OPENBLAS_NUM_THREADS=1 CITY_YOLO="${CITY_YOLO:-1}" CITY_BT_WINDOW=0
export ROS_DISTRO="${ROS_DISTRO:-humble}"
export COURSE_PAIRED=0
case "${1:-sim}" in
    sim|paired)
        if [ "${1:-sim}" = paired ]; then
            [ "${COURSE_PHASE2:-0}" = 1 ] || { echo 'paired requires phase2'; exit 2; }
            : "${COURSE_LIMO_HOST:?Set COURSE_LIMO_HOST=wego@LIMO_IP}"
            export COURSE_PAIRED=1 ROS_DOMAIN_ID=168
        fi
        export CITY_MR=0 COURSE_REAL_DDS=0
        # Optional native Humble TF fix, isolated from the system installation.
        if [ "$ROS_DISTRO" = humble ] && [ -f "$PWD/disaster_city/runtime/native_tf2/setup.bash" ]; then
            export CITY_ROS_OVERLAY="${CITY_ROS_OVERLAY:-$PWD/disaster_city/runtime/native_tf2/setup.bash}"
            printf 'ROS overlay: %s\n' "$CITY_ROS_OVERLAY"
        fi
        ;;
    mixed) export CITY_MR=1 COURSE_REAL_DDS=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ;;
    *) echo 'Usage: run_work_course.sh [sim|mixed|paired]' >&2; exit 2 ;;
esac
if [ "$CITY_YOLO" = 1 ] && [ -z "${CITY_YOLO_PYTHON:-}" ]; then
    for interpreter in "${VIRTUAL_ENV:-/nonexistent}/bin/python" "$HOME/.venvs/human-yolo/bin/python" "$HOME/yolo_crosswalk/.venv/bin/python" python3; do
        if "$interpreter" -c 'import ultralytics' >/dev/null 2>&1; then
            export CITY_YOLO_PYTHON="$interpreter"
            break
        fi
    done
    if [ -z "${CITY_YOLO_PYTHON:-}" ]; then
        echo 'Set CITY_YOLO_PYTHON to a ROS-compatible Python with ultralytics installed.' >&2
        exit 1
    fi
fi
exec bash scripts/run_disaster_city.sh
