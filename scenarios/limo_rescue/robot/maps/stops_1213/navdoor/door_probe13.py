import time,sys,math,numpy as np,rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import BackUp
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from limo_msgs.msg import LimoStatus
from rclpy.qos import qos_profile_sensor_data as qos
sys.path.insert(0,'/home/wego/omx_models/Task55_plus018000')
sys.path.append("/home/wego/.local/lib/python3.10/site-packages")
from readstate import measured
rclpy.init();n=rclpy.create_node('door_pull_sample')
c=ActionClient(n,BackUp,'backup')
sc=[];od=[];st=[]
for topic,typ,buf in [('/scan',LaserScan,sc),('/odom',Odometry,od),('/limo_status',LimoStatus,st)]:n.create_subscription(typ,topic,buf.append,qos)
def pump(t):
 end=time.monotonic()+t
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
def pose():
 m=od[-1];p=m.pose.pose
 return np.array([p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w)])
def panel():
 v=[]
 for m in sc[-7:]:
  a=m.angle_min+np.arange(len(m.ranges))*m.angle_increment;r=np.array(m.ranges)
  x=.103+r*np.cos(a);y=r*np.sin(a);ok=(abs(y)<.15)&(x>.22)&(x<.37)
  if ok.sum()<45:continue
  b,d=np.polyfit(y[ok],x[ok],1)
  if np.std(x[ok]-b*y[ok])<.006:v.append([math.degrees(math.atan(-b)),d])
 if len(v)<5 or np.std(v,axis=0)[0]>.9:sys.exit('unstable door')
 return np.median(v,axis=0)
def verify():
 q=np.array(measured());pump(.85)
 print(len(st),len(sc),len(od),st[-1] if st else None)
 if not st or not sc or not od or st[-1].control_mode!=1 or st[-1].error_code:sys.exit('mode or data')
 for m in [sc[-1],od[-1]]:
  if abs(time.time()-m.header.stamp.sec-m.header.stamp.nanosec*1e-9)>.35:sys.exit('stale')
 if abs(od[-1].twist.twist.linear.x)>.004 or abs(od[-1].twist.twist.angular.z)>.012:sys.exit('not stopped')
 if np.max(abs(q-[-31.025, 22.676, 3.516, -55.195, -0.088, 6.504]))>2:sys.exit('arm deviation')
 print('panel deg,m',panel(),'odom',pose(),'arm',q.round(2),flush=True)
pump(2);verify()
if sys.argv[1:]!=['--trial']:
 a,d=panel()
 print('backup ready:',c.server_is_ready(),'geometry:',1<a<8 and .28<d<.32)
 sys.exit()
p0=pose();a0,d0=panel()
if not (1<a0<8 and .28<d0<.32 and c.server_is_ready()):sys.exit('initial geometry or server')
for k in range(3):
 g=BackUp.Goal();g.target.x=-.015;g.speed=.015;g.time_allowance.sec=2
 f=c.send_goal_async(g);rclpy.spin_until_future_complete(n,f,timeout_sec=2)
 if not f.done() or not f.result().accepted:sys.exit('no goal')
 h=f.result();f=h.get_result_async()
 try:
  rclpy.spin_until_future_complete(n,f,timeout_sec=3)
  if not f.done() or f.result().status!=4:sys.exit('backup stopped')
 finally:
  if not f.done():rclpy.spin_until_future_complete(n,h.cancel_goal_async(),timeout_sec=2)
 pump(.55);verify()
 a,d=panel();delta=pose()-p0;turn=math.degrees(math.remainder(delta[2],2*math.pi));opened=a0-a-turn
 travel=np.linalg.norm(delta[:2]);print('opened',opened,'travel',travel,flush=True)
 if abs(turn)>1.2 or opened<1.0 or opened>=6.5 or travel>.042 or abs(d-d0)>.009 or abs(travel-.40*math.radians(opened))>.012:break
