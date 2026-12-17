#!/usr/bin/env bash
# Portable phase 2 launcher for ROS 2 Humble on Ubuntu 22.04.
set -eo pipefail
base=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
demo="$base/scenarios/disaster_city_demo"
mode=${1:-sim3}
env_dir="${PHASE2_VENV:-$HOME/.venvs/limo-phase2}"
export ROS_DISTRO=humble ROS_DOMAIN_ID=158 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
case "$mode" in
    paired3)
        : "${COURSE_LIMO_HOST:?Set COURSE_LIMO_HOST=wego@LIMO_IP}"
        export ROS_DOMAIN_ID=168 ;;
    paired-start|paired-stop) export ROS_DOMAIN_ID=168 ;;
    setup|check|sim|sim3|start) unset COURSE_LIMO_HOST ;;
    *) echo "Usage: bash run_yolo_sim.sh {setup|check|sim3|start|paired3|paired-start|paired-stop}" >&2; exit 2 ;;
esac

if [[ "$mode" == setup ]]; then
    # Use a dedicated Python for torch; Nav2 and the mission keep Ubuntu's NumPy.
    if [[ -e "$env_dir" && ! -f "$env_dir/.phase2-managed" ]]; then
        echo "기존 폴더를 보호합니다. PHASE2_VENV에 새 경로를 지정하세요: $env_dir" >&2
        exit 1
    fi
    mkdir -p "$env_dir"
    touch "$env_dir/.phase2-managed"
    /usr/bin/python3 -m venv --without-pip --system-site-packages "$env_dir"
    site=$("$env_dir/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
    feeds=(--extra-index-url https://download.pytorch.org/whl/cpu)
    if [[ -n "${CITY_YOLO_WHEELS:-}" ]]; then
        feeds=(--no-index --find-links "$CITY_YOLO_WHEELS")
    fi
    /usr/bin/python3 -m pip install --target "$site" --upgrade --ignore-installed \
        --no-compile --no-cache-dir --no-deps --require-hashes --only-binary=:all: \
        "${feeds[@]}" -r "$demo/requirements-phase2-cpu.txt"
    export CITY_YOLO_PYTHON="$env_dir/bin/python"
    mode=check
fi

export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
if [[ -n "${CITY_ROS_OVERLAY:-}" ]]; then
    source "$CITY_ROS_OVERLAY"
elif [[ -f "$demo/disaster_city/runtime/native_tf2/setup.bash" ]]; then
    export CITY_ROS_OVERLAY="$demo/disaster_city/runtime/native_tf2/setup.bash"
    source "$CITY_ROS_OVERLAY"
fi
export FASTRTPS_DEFAULT_PROFILES_FILE="$demo/resource/exploration_fastdds.xml"
case "$mode" in
    start|paired-start|paired-stop)
        exec timeout 15s ros2 service call "/disaster/phase2/${mode#paired-}" std_srvs/srv/Trigger '{}' ;;
esac
export CITY_YOLO=1 YOLO_AUTOINSTALL=false YOLO_OFFLINE=true
export CITY_YOLO_PYTHON="${CITY_YOLO_PYTHON:-$env_dir/bin/python}"
if [[ ! -x "$CITY_YOLO_PYTHON" ]]; then
    echo '먼저 bash run_yolo_sim.sh setup 을 실행하거나 CITY_YOLO_PYTHON을 지정하세요.' >&2
    exit 1
fi
cd "$demo"
if [[ "$mode" == check ]]; then
    python3 - <<'PY'
import tempfile
from pathlib import Path
import tkinter, PIL.ImageTk, webots_ros2_driver
from disaster_city.work_course.profile import build
from disaster_city.work_course.mapping import CourseMap
from disaster_city.work_course.policy import CoursePPO
from disaster_city.work_course.paired import Pair
from disaster_city.mission_node import Runtime
with tempfile.TemporaryDirectory() as tmp:
    for name, pose in [('sim3', None), ('paired3', (.41, .05, -2.916))]:
        cfg = build(Path(tmp), phase2=True, merge=True, third=True, prepared_pose=pose)
        CoursePPO(CourseMap(Path(tmp)/'city.pgm'), cfg)
        print(name, '지도·PPO 확인', cfg['starts'])
PY
    "$CITY_YOLO_PYTHON" - <<'PY'
import numpy as np
from disaster_city.yolo_node import CourseModel, torch
torch.set_num_threads(3)
model = CourseModel('disaster_city/models/work_course_yolo.pt')
model.detect(np.zeros((240, 320, 3), dtype=np.uint8))
print('YOLO CPU 추론 확인', model.model.names)
PY
    exit
fi
exec bash scripts/run_work_course_phase2.sh "$mode"
