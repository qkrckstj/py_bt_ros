import argparse,json
from pathlib import Path
import rclpy, numpy as np,time
from math import *
from scipy.spatial import cKDTree
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
import sys
sys.path.insert(0,str(Path.home()/'go_saved_pose'))
from localization_mode import lock_owner, Modes
owner_lock=lock_owner()
parser=argparse.ArgumentParser()
parser.add_argument('--resume-pose',type=Path,
                    help='last accepted map pose, used only as a scan-matching seed')
args,ros_args=parser.parse_known_args()
rclpy.init(args=ros_args);n=rclpy.create_node('start_map_tf')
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
j,i=np.indices(im.shape);X=i*.05+origin[0]+.025;Y=j*.05+origin[1]+.025
mask=(im==0)&(((Y<.46)&(X>.15)&(Y<.36*X-.4))|((X>1.96)&(Y<3.4)&(X>2.63-.24*Y)))
mask&=~((Y>.5)&(Y<1.8)&(X<2.37))
dist=distance_transform_edt(~mask)*.05
start=yaml.safe_load(open('../waypoints.yaml'))['waypoints']['start']
seed_pose=np.array([start['x_m'],start['y_m'],start['yaw_rad']])
if args.resume_pose:
 saved=json.loads(args.resume_pose.read_text())
 seed_pose=np.array(saved['map_pose'],dtype=float)
 if seed_pose.shape!=(3,) or not np.all(np.isfinite(seed_pose)):
  raise ValueError('Invalid resume pose')
 n.get_logger().info('Resuming scan matching around the last accepted pose; no map TF until a new scan is accepted.')
from bisect import bisect_left
from collections import deque
from math import remainder, tau


class ScanOdometry:
    def __init__(self):
        self.samples = deque(maxlen=512)

    def add(self, stamp, pose):
        if self.samples and stamp < self.samples[-1][0]:
            self.samples.clear()
        if self.samples and stamp == self.samples[-1][0]:
            self.samples.pop()
        self.samples.append((stamp, pose))

    def at(self, stamp):
        samples = self.samples
        if not samples:
            return None
        i = bisect_left([entry[0] for entry in samples], stamp)
        if i < len(samples) and samples[i][0] == stamp:
            return samples[i][1]
        if i == len(samples):
            return samples[-1][1] if stamp - samples[-1][0] <= .05 else None
        if i == 0:
            return None
        t0, a = samples[i-1]
        t1, b = samples[i]
        if t1 - t0 > .15:
            return None
        f = (stamp - t0) / (t1 - t0)
        return (a[0]+f*(b[0]-a[0]), a[1]+f*(b[1]-a[1]),
                remainder(a[2]+f*remainder(b[2]-a[2], tau), tau))

history=ScanOdometry()
def seconds(stamp):
 return stamp.sec + stamp.nanosec * 1e-9
odom=None;offset=None;last=0;count=0;last_warning=0
recovery_offset=None;recovery_count=0
def onodom(m):
 global odom,last_warning
 p=m.pose.pose;odom=(p.position.x,p.position.y,2*atan2(p.orientation.z,p.orientation.w))
 history.add(seconds(m.header.stamp),odom)
 br.sendTransform(tf('odom','base_link',*odom,m.header.stamp))
 if offset is not None:
  # A failed scan does not invalidate the last measured map/odom alignment.
  # Propagate it using incoming odometry until a new scan correction is accepted.
  br.sendTransform(tf('map','odom',*offset,m.header.stamp))
  now=time.monotonic()
  if now-last>2 and now-last_warning>5:
   last_warning=now
   n.get_logger().warning(f'No accepted scan for {now-last:.1f}s; map pose is propagated by odometry.')
def note(*args):
 print(time.time(),*args,file=__import__('sys').stderr,flush=True)
class ShortWall:
 """Constrain only the normal and heading of the straight east perimeter."""
 def __init__(self,mask,X,Y):
  self.samples=deque(maxlen=5)
  rows=np.flatnonzero((Y[:,0]>=1.82)&(Y[:,0]<=2.59)&mask.any(axis=1))
  # Map cells span the thickness of the mapped wall. Use its centreline.
  self.slope,self.intercept=np.polyfit(Y[rows,0],[np.median(X[j,mask[j]]) for j in rows],1)
  self.normal=np.array([1.,-self.slope])/hypot(1.,self.slope)
  self.heading=atan2(1.,self.slope)

 def estimate(self,p,prior,stamp):
  x,y,t=prior
  if not (1.75<x<2.35 and 1.85<y<2.43):return None
  world=p@[[cos(t),sin(t)],[-sin(t),cos(t)]]+[x,y]
  near=(world[:,1]>1.82)&(world[:,1]<2.59)&(p[:,1]<-.14)
  near &= abs(world[:,0]-self.slope*world[:,1]-self.intercept)<.095
  q=p[near]
  if len(q)<38:return None
  for _ in range(2):
   c=q.mean(0)
   axis=np.linalg.svd(q-c,full_matrices=False)[2][0]
   if axis[0]<0:axis=-axis
   n=np.array([axis[1],-axis[0]])
   residual=(q-c)@n
   if _==0:
    q=q[abs(residual)<.018]
    if len(q)<38 or len(q)<.85*near.sum():return None
  if np.ptp(q@axis)<.28 or np.sqrt(np.mean(residual**2))>.009:return None
  if np.max(np.diff(np.sort(q@axis)))>.045:return None
  dh=remainder(self.heading-atan2(axis[1],axis[0])-t,tau)
  dr=self.intercept*self.normal[0]-prior[:2]@self.normal-c@n
  if abs(dh)>radians(6) or abs(dr)>.07:return None
  if self.samples and not 0<stamp-self.samples[-1][0]<.30:self.samples.clear()
  self.samples.append((stamp,dr,dh))
  if len(self.samples)<5:return None
  values=np.array(self.samples)[:,1:]
  if np.any(np.ptp(values,axis=0)>[.025,radians(3)]):return None
  dr,dh=np.median(values,axis=0)
  return prior+np.r_[self.normal*dr,dh]

short_wall=ShortWall(mask,X,Y)
short_mode=False

def scan(m):
 global short_mode
 global offset,last,count,recovery_offset,recovery_count
 if not odom:return
 stamp=seconds(m.header.stamp)
 age=n.get_clock().now().nanoseconds*1e-9-stamp
 if not -.05<=age<.38:return
 sample=history.at(stamp)
 if sample is None:return
 a,b,h=sample
 if offset:
  dx,dy,r=offset
  prior=np.array([dx+a*cos(r)-b*sin(r),dy+a*sin(r)+b*cos(r),atan2(sin(h+r),cos(h+r))])
 else:prior=seed_pose.copy()
 r=np.array(m.ranges);ang=m.angle_min+np.arange(len(r))*m.angle_increment
 ok=(r>.22)&(r<7)
 if ok.sum()<40:note('few rays',ok.sum());return
 p=np.stack([r[ok]*np.cos(ang[ok])+.103,r[ok]*np.sin(ang[ok])],1)
 def err(v):
  x,y,t=v;c,s=cos(t),sin(t)
  u=(p@[[c,s],[-s,c]]+[x,y]-origin)/.05-.5
  return map_coordinates(dist,u.T[::-1],order=1,cval=.6)
 p=p[err(prior)<.13]
 if len(p)<38:return
 short=np.linalg.norm(np.ptp(p,axis=0))<.55
 if short:
  fit=short_wall.estimate(p,prior,stamp)
  if fit is None:return
 else:
  short_wall.samples.clear()
  def cost(v):return np.r_[err(v),(v-prior)*[4.,4.,3.]]
  fit=least_squares(cost,prior,bounds=(prior-[.055,.055,.045],prior+[.055,.055,.045]),max_nfev=10,loss='cauchy',f_scale=.04).x
 score=np.mean(err(fit)<.08)
 if score<.76 or np.median(err(fit))>.05:return
 if short_mode!=short:
  note('east wall + odom along wall' if short else 'perimeter matching')
  short_mode=short
 x,y,t=prior+(.12 if short else .24)*(fit-prior)
 r=t-h
 offset=(x-a*cos(r)+b*sin(r),y-a*sin(r)-b*cos(r),r)
 last=time.monotonic()-max(0.,age);count+=1
 if count%2==0:print(f"{time.time()} {x} {y} {t} {score}",flush=True)
n.create_subscription(Odometry,'/odom',onodom,qos_profile_sensor_data)
n.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
rclpy.spin(n)
