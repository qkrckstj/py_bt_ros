#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
root=$PWD
case "${1:-}" in
  candle2) goal=candle2_work.yaml ;;
  doll) goal=doll_wall_reference.yaml ;;
  *) echo '현재 놓인 위치를 지정하세요. start_walls.sh candle2 또는 start_walls.sh doll'; exit 2 ;;
esac
source /opt/ros/humble/setup.bash
source ~/wego_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec 9>"$root/.wall.lock"
flock -n 9 || { echo '외벽 추정이 이미 실행 중입니다.'; exit 1; }
dir=$(mktemp -d "$root/exterior.XXXXXX")
/usr/bin/python3 -s - "$goal" "$dir/start.json" <<'PY'
import sys,json,math,yaml,time,rclpy
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time
from pathlib import Path
from precision import Exterior
g=yaml.safe_load(Path(sys.argv[1]).read_text())
Exterior(Path.home()/'maps/stops_1213',g['map_sha256'])
rclpy.init(args=[])
n=rclpy.create_node('check_wall_start')
buf=Buffer()
listener=TransformListener(buf,n)
deadline=time.monotonic()+2
while time.monotonic()<deadline:
    rclpy.spin_once(n,timeout_sec=.05)
if (buf.can_transform('map','odom',Time()) or buf.can_transform('odom','base_link',Time())
        or 'start_map_tf' in n.get_node_names()):
    sys.exit('기존 위치 추정 또는 TF 발행 중. 중복 실행하지 않습니다.')
if not all(n.count_publishers(t) for t in ['/scan','/odom']):
    sys.exit('차체와 라이다를 먼저 켜세요.')
Path(sys.argv[2]).write_text(json.dumps({'map_pose':[g['x'],g['y'],math.radians(g['yaw_deg'])]}))
rclpy.shutdown()
PY
cd ~/maps/stops_1213/navdoor
/usr/bin/python3 -su "$root/wall16.py" --resume-pose "$dir/start.json" | tee "$dir/wall.log"
