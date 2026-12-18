import rclpy,time,math,sys
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from limo_msgs.msg import LimoStatus
from rclpy.qos import qos_profile_sensor_data
from math import *
rclpy.init();n=rclpy.create_node('door_approach');pub=n.create_publisher(Twist,'/cmd_vel',1);data={};clock=time.monotonic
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
poll(7);X,Y,A=read();print(X,Y,A,flush=True)
dist,turn,final=map(float,sys.argv[1:]);assert 0<=dist<=1.35 and max(abs(turn),abs(final))<.55
start=clock();stage=0;last=0;speed=0
try:
 while clock()-start<27:
  poll(.05);x,y,a=read();q=wrap(a-A)
  u=(x-X)*cos(A+turn)+(y-Y)*sin(A+turn);v=(x-X)*sin(A+turn)-(y-Y)*cos(A+turn)
  assert abs(v)<.085 and abs(q)<.66 and -.03<u<dist+.035,(u,v,q)
  if clock()-last>.8:print(stage,round(u,3),round(v,3),round(q,3),flush=True);last=clock()
  m=Twist()
  if stage==0 and abs(turn-q)<.027:stage=1
  if stage==1 and dist-u<.012:stage=2
  target=final if stage==2 else turn+(max(-.12,min(.12,2*v)) if stage==1 else 0)
  e=target-q
  if stage==2 and abs(e)<.024:print('done',u,v,q);break
  if stage==1 and abs(e)<.14:
   speed=min(speed+.009,.085,max(.028,(dist-u)*.8));m.linear.x=speed
  if abs(e)>.012:m.angular.z=copysign(min(.23,max(.075,1.6*abs(e))),e)
  scan=data["/scan"][1];front=[r for k,r in enumerate(scan.ranges) if abs(scan.angle_min+k*scan.angle_increment)<.60 and .07<r<9]
  assert len(front)>10 and min(front)>.30,(len(front),min(front,default=0))
  pub.publish(m)
 else:raise RuntimeError('timeout')
finally:
 for _ in range(10):pub.publish(Twist());time.sleep(.03)
