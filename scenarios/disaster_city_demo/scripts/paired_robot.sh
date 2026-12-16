#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source "$HOME/wego_ws/install/setup.bash"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1
# Keep Ubuntu's compiled SciPy and NumPy together, even if pip installed
# NumPy 2 in ~/.local or /usr/local. Scope this to the receiver only.
receiver_python=(env "PYTHONPATH=/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}" /usr/bin/python3 -s)
case "$1" in
    check|bringup)
        "${receiver_python[@]}" - <<'PYTHON'
import numpy
import scipy.ndimage
from disaster_city.work_course.paired_robot import Receiver
print(f"paired 준비 확인 완료. NumPy {numpy.__version__} ({numpy.__file__}), SciPy {scipy.__version__}")
PYTHON
        if [ "$1" = check ]; then exit 0; fi
        "${receiver_python[@]}" - <<'PYTHON'
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from disaster_city.work_course.gate import room_reference
room_reference(Path(get_package_share_directory('wego_2d_nav'))/'maps/map.yaml',
               Path('disaster_city/runtime/paired_room'))
PYTHON
        exec ros2 launch "$PWD/scripts/real_work_course.launch.py" paired:=true drive:=true ;;
    capture|serve)
        exec 8>"$HOME/work_course_pair/receiver.lock"
        flock -n 8 || { echo '다른 실물 연결이 실행 중입니다.' >&2; exit 1; }
        exec "${receiver_python[@]}" -m disaster_city.work_course.paired_robot "$1" ;;
    *) exit 2 ;;
esac
