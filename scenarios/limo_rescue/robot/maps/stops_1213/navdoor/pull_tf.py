import rclpy, numpy as np,time
from math import *
from scipy.spatial import cKDTree
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=rclpy.create_node('start_map_tf')
br=TransformBroadcaster(n);sb=StaticTransformBroadcaster(n)
def tf(a,b,x,y,t,stamp,z=0.):
 m=TransformStamped();m.header.stamp=stamp;m.header.frame_id=a;m.child_frame_id=b
 m.transform.translation.x=float(x);m.transform.translation.y=float(y);m.transform.translation.z=z
 m.transform.rotation.z=sin(t/2);m.transform.rotation.w=cos(t/2)
 return m
sb.sendTransform(tf('base_link','laser_link',.103,0.,0.,n.get_clock().now().to_msg(),-.034))
from scipy.ndimage import distance_transform_edt,map_coordinates
from scipy.optimize import least_squares
import yaml
meta=yaml.safe_load(open('../map.yaml'));origin=np.array(meta['origin'][:2])
raw=open('../map.pgm','rb').read();im=np.frombuffer(raw[-142*184:],dtype=np.uint8).reshape(184,142)[::-1]
dist=distance_transform_edt(im!=0)*.05
start=yaml.safe_load(open('../waypoints.yaml'))['waypoints']['door']
odom=None;offset=None;last=0;count=0
def onodom(m):
 global odom
 p=m.pose.pose;odom=(p.position.x,p.position.y,2*atan2(p.orientation.z,p.orientation.w))
 br.sendTransform(tf('odom','base_link',*odom,m.header.stamp))
 if offset and time.monotonic()-last<.38:br.sendTransform(tf('map','odom',*offset,m.header.stamp))
def scan(m):
 global offset,last,count
 if not odom:return
 a,b,h=odom
 if offset:
  dx,dy,r=offset
  prior=np.array([dx+a*cos(r)-b*sin(r),dy+a*sin(r)+b*cos(r),atan2(sin(h+r),cos(h+r))])
 else:prior=np.array([start['x_m'],start['y_m'],start['yaw_rad']])
 r=np.array(m.ranges);ang=m.angle_min+np.arange(len(r))*m.angle_increment
 ok=(r>.22)&(r<7)
 if ok.sum()<85:return
 p=np.stack([r[ok]*np.cos(ang[ok])+.103,r[ok]*np.sin(ang[ok])],1)
 def err(v):
  x,y,t=v;c,s=cos(t),sin(t)
  u=(p@[[c,s],[-s,c]]+[x,y]-origin)/.05-.5
  return map_coordinates(dist,u.T[::-1],order=1,cval=.6)
 def cost(v):return np.r_[err(v),(v-prior)*[6.,6.,4.]]
 if offset is None:
  seeds=(prior+[i,j,k] for i in (-.12,0,.12) for j in (-.12,0,.12) for k in np.arange(-.30,.301,.06))
  seed=min(seeds,key=lambda v:np.mean(np.minimum(err(v),.12)))
  fit=least_squares(err,seed,max_nfev=24,loss='cauchy',f_scale=.065).x
  score=np.mean(err(fit)<.11)
  if score<.65 or np.linalg.norm((fit-prior)[:2])>.20 or abs(fit[2]-prior[2])>.30:return
  x,y,t=fit
 else:
  fit=least_squares(cost,prior,max_nfev=9,loss='cauchy',f_scale=.065).x
  score=np.mean(err(fit)<.11)
  if score<.48 or np.linalg.norm(fit-prior)>.115:return
  x,y,t=prior+.14*(fit-prior)
 r=t-h
 offset=(x-a*cos(r)+b*sin(r),y-a*sin(r)-b*cos(r),r)
 last=time.monotonic();count+=1
 if count%2==0:print(f"{time.time()} {x} {y} {t} {score}",flush=True)
n.create_subscription(Odometry,'/odom',onodom,qos_profile_sensor_data)
n.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
rclpy.spin(n)
