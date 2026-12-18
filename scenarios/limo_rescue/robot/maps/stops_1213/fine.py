import rclpy,time,math,sys
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from limo_msgs.msg import LimoStatus
from rclpy.qos import qos_profile_sensor_data
from math import *
rclpy.init();n=rclpy.create_node('return_start_single');pub=n.create_publisher(Twist,'/cmd_vel',1);data={};clock=time.monotonic
for topic,typ in [('/odom',Odometry),('/limo_status',LimoStatus),('/scan',LaserScan)]:
 n.create_subscription(typ,topic,lambda m,k=topic:data.update({k:(clock(),m)}),qos_profile_sensor_data)
def poll(dt):
 end=clock()+dt
 while clock()<end:rclpy.spin_once(n,timeout_sec=.01)
def read():
 assert len(data)==3 and all(clock()-t<(.15 if k=='/odom' else 1.3 if k=='/limo_status' else .45) for k,(t,m) in data.items()),{k:clock()-t for k,(t,m) in data.items()}
 s=data['/limo_status'][1];assert (s.vehicle_state,s.control_mode,s.error_code,s.motion_mode)==(0,1,0,0)
 assert n.count_publishers('/cmd_vel')==1 and pub.get_subscription_count()==1
 p=data['/odom'][1].pose.pose
 return p.position.x,p.position.y,2*atan2(p.orientation.z,p.orientation.w)
def wrap(a):return atan2(sin(a),cos(a))
poll(3);X,Y,A=read();print(X,Y,A,flush=True)
import numpy as np
from scipy.spatial import cKDTree
def pts(r,a):
 ok=(r>.23)&(r<8)
 return np.stack([r[ok]*np.cos(a[ok])+.103,r[ok]*np.sin(a[ok])],1)
ref=np.load('start_ref.npz');tree=cKDTree(pts(ref['r'],ref['a']))
def fit(m,x,y,t):
 p=pts(np.array(m.ranges),m.angle_min+np.arange(len(m.ranges))*m.angle_increment)
 for _ in range(10):
  c,s=cos(t),sin(t);u=p@[[c,s],[-s,c]]
  d,j=tree.query(u+[x,y]);ok=d<.13
  assert ok.sum()>45 and ok.mean()>.32,(ok.sum(),ok.mean())
  w=1/(1+(d[ok]/.055)**2)
  b=tree.data[j[ok]]-u[ok]-[x,y]
  h=np.zeros((len(b),2,3));h[:,0,0]=1;h[:,1,1]=1;h[:,0,2]=-u[ok,1];h[:,1,2]=u[ok,0]
  dx,dy,dt=np.linalg.lstsq((h*w[:,None,None]).reshape(-1,3),(b*w[:,None]).flatten(),rcond=None)[0]
  x+=dx;y+=dy;t+=dt
 return x,y,t
x,y,t=-.007,.046,-1.135;stage=0;last=None;start=clock();i=0
try:
 while clock()-start<33:
  poll(.025);read();ts,m=data['/scan']
  assert clock()-ts<.32
  if ts==last:continue
  last=ts;v=fit(m,x,y,t)
  assert hypot(v[0]-x,v[1]-y)<.055 and abs(v[2]-t)<.12,v
  x,y,t=v
  if i%6==0:print(stage,round(x,3),round(y,3),round(t,3),flush=True)
  i+=1
  if i<5:continue
  assert -.08<x<.09 and -.075<y<.26 and -1.78<t<.18
  cmd=Twist()
  if stage==0 and abs(t+1.15)<.045:stage=1
  if stage==1 and y<-.032:stage=2
  e=(-1.15 if stage<2 else 0)-t
  if stage==2 and abs(t)<.032:print('end',x,y,t);break
  if stage==1:
   assert abs(e)<.16
   cmd.linear.x=min(.06,max(.028,(y+.04)*.65));assert min([r for k,r in enumerate(m.ranges) if abs(m.angle_min+k*m.angle_increment)<.55 and r>.09]+[9])>.20
  elif abs(e)>.02:cmd.angular.z=float(copysign(min(.20,max(.065,abs(e)*.85)),e))
  pub.publish(cmd)
 else:raise RuntimeError('timeout')
finally:
 for _ in range(10):pub.publish(Twist());time.sleep(.03)
