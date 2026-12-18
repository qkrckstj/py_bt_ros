import rclpy, numpy as np,time
from math import *
from scipy.spatial import cKDTree
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=rclpy.create_node('door_reference_tf')
br=TransformBroadcaster(n);sb=StaticTransformBroadcaster(n)
def tf(a,b,x,y,t,stamp,z=0.):
 m=TransformStamped();m.header.stamp=stamp;m.header.frame_id=a;m.child_frame_id=b
 m.transform.translation.x=float(x);m.transform.translation.y=float(y);m.transform.translation.z=z
 m.transform.rotation.z=sin(t/2);m.transform.rotation.w=cos(t/2)
 return m
sb.sendTransform(tf('base_link','laser_link',.103,0.,0.,n.get_clock().now().to_msg(),-.034))
def pts(r,a):
 ok=(r>.1)&(r<8)
 return np.stack([r[ok]*np.cos(a[ok])+.103,r[ok]*np.sin(a[ok])],1)
ref=np.load('door_ref.npz');tree=cKDTree(pts(ref['r'],ref['a']))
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
 assert (d<.07).mean()>.54
 return x,y,t
door=tree
ref=np.load('../start_ref.npz')
start=cKDTree(pts(ref['r'],ref['a']))
def switch(p,inv):
 x,y,t=p; g=radians(19.645);d=g-radians(12.972)
 a=1.3621*cos(g)+.128*sin(g);b=-1.3621*sin(g)+.128*cos(g)
 if inv:return (x*cos(d)+y*sin(d)-a,-x*sin(d)+y*cos(d)-b,t-d)
 return ((x+a)*cos(d)-(y+b)*sin(d),(x+a)*sin(d)+(y+b)*cos(d),t+d)
pose=switch((.009,-.05,-.287),True);odom=None;offset=None;last=0;count=0
def onodom(m):
 global odom
 p=m.pose.pose;odom=(p.position.x,p.position.y,2*atan2(p.orientation.z,p.orientation.w))
 br.sendTransform(tf('odom','base_link',*odom,m.header.stamp))
 if offset and time.monotonic()-last<.4:br.sendTransform(tf('map','odom',*offset,m.header.stamp))
def scan(m):
 global pose,offset,last,count,tree
 if not odom:return
 a,b,h=odom;g=radians(19.645)
 if offset:
  dx,dy,r=offset;X=dx+a*cos(r)-b*sin(r)-.521;Y=dy+a*sin(r)+b*cos(r)+.0324
  guess=(X*cos(g)+Y*sin(g),-X*sin(g)+Y*cos(g),atan2(sin(r+h-g),cos(r+h-g)))
 else:guess=pose
 u=guess
 use_start=guess[0]<-.305
 tree=start if use_start else door
 try:
  z=fit(m,*(switch(guess,False) if use_start else guess))
  if use_start:z=switch(z,True)
  if hypot(z[0]-guess[0],z[1]-guess[1])<.16 and abs(z[2]-guess[2])<.19:
   alpha=.48
   u=tuple(i+alpha*(j-i) for i,j in zip(guess,z))
 except (AssertionError,ValueError):pass
 pose=u;x,y,t=pose;a,b,h=odom;g=radians(19.645);r=g+t-h
 offset=(.521+x*cos(g)-y*sin(g)-a*cos(r)+b*sin(r),-.0324+x*sin(g)+y*cos(g)-a*sin(r)-b*cos(r),r)
 last=time.monotonic();count+=1
 if count%5==0: print(time.time(),*pose,flush=True)
n.create_subscription(Odometry,'/odom',onodom,qos_profile_sensor_data)
n.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
rclpy.spin(n)
