import time,rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data as qos
from pathlib import Path
import subprocess
rclpy.init()
n=rclpy.create_node("door_input_check")
seen={}
moving=[]
def vel(m):
 if any(abs(v)>.001 for v in (m.linear.x,m.linear.y,m.angular.z)):moving.append(True)
n.create_subscription(Twist,'/cmd_vel',vel,qos)
drivers=[('/scan',LaserScan,'ydlidar_ros2_driver','ydlidar.launch.py','/dev/ydlidar'),('/odom',Odometry,'limo_base','limo_base.launch.py','/dev/ttylimo')]
for t,cls,*_ in drivers:
 n.create_subscription(cls,t,lambda msg,t=t:seen.update({t:time.monotonic()}),qos)
def pump(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.08)
pump(2)
for t,cls,pkg,launch,dev in drivers:
 if n.count_publishers(t) or t in seen:continue
 if moving:raise SystemExit('Active velocity commands; driver startup stopped')
 if not Path(dev).exists() or subprocess.run(['fuser',dev],capture_output=True).returncode==0:raise SystemExit(dev+' unavailable or busy')
 with open(pkg+'.log','w') as log:
  p=subprocess.Popen(['ros2','launch',pkg,launch],stdin=subprocess.DEVNULL,stdout=log,stderr=log,start_new_session=True)
 Path(pkg+'.pid').write_text(str(p.pid))
 print('Started',pkg,flush=True)
for _ in range(32):
 pump(.5)
 if all(time.monotonic()-seen.get(t,-10)<.5 for t,*_ in drivers):
  print('Live /scan and /odom');break
else:raise SystemExit('Missing inputs: '+str([t for t,*_ in drivers if time.monotonic()-seen.get(t,-10)>=.5]))
