#!/bin/bash
set -e
cd ~/maps/stops_1213/navdoor
source ~/wego_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1
case "$1" in move|align|check) ;; *) echo 'choose move, align or check'; exit 2;; esac
python3 -su - "$1" <<'PY'
import time,asyncio,rclpy,math,yaml
from from_start25 import Door
from pathlib import Path
p=yaml.safe_load(Path('../waypoints.yaml').read_text())['waypoints']['start']
for attempt in range(20):
    try:
        with open("start_map.log","rb") as f:
            f.seek(max(0,f.seek(0,2)-2048))
            t,x,y,r,s=map(float,f.readlines()[-1].split())
        if 0<=time.time()-t<1:break
    except (OSError,IndexError,ValueError):pass
    time.sleep(.25)
else:raise SystemExit("No fresh map pose. Check lidar and place LIMO near saved start facing the recorded direction.")
if not (0<=time.time()-t<1 and s>=.6 and math.hypot(x-p['x_m'],y-p['y_m'])<.20 and abs(r-p['yaw_rad'])<.3):
    raise SystemExit('Check start pose and localization')
rclpy.init()
try:
    agent=Door()
    import sys
    if not agent.nav.wait_for_server(timeout_sec=6):raise SystemExit("Nav2 not ready")
    print("start",x,y,math.degrees(r),"score",s)
    if sys.argv[1]=="check":print("READY (no motion)");raise SystemExit(0)
    result=asyncio.run(agent.move('door',None))
    print('Nav2:',result)
    if result!='succeeded':raise SystemExit(1)
finally:rclpy.shutdown()
PY
if [ "$1" = align ]; then
 sleep 1
 exec python3 -su run25.py
fi
