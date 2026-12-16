"""Single output owner for simulated robot commands; local peer avoidance only."""
import os
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from .peer_avoidance import filter_command, DEFAULT_SEPARATION, cone_risk
from .work_course.gate import warning_indices, SEPARATION
from std_msgs.msg import Bool

class PeerGuard(Node):
    def __init__(self):
        super().__init__('city_peer_guard')
        self.robots=[];self.pose_at=-1e9;self.commands={};self.grid=None
        self.merge = os.getenv('COURSE_MERGE') == '1'
        self.separation = SEPARATION if self.merge else DEFAULT_SEPARATION
        self.radius=.16 if os.environ.get('CITY_WORK_COURSE')=='1' else .28
        self.n=self.declare_parameter('robots',10).value
        self.crossing_at = -math.inf
        self.crossing_pairs = []
        if (self.merge and self.n == 3 and os.getenv('COURSE_PAIRED') == '0'
                and os.getenv('COURSE_REAL_DDS') == '0'):
            self.create_subscription(String, '/disaster/observation', self.crossings, 1)
        self.pubs=[self.create_publisher(Twist,f'/robot{i+1}/cmd_vel',10) for i in range(self.n)]
        for i in range(self.n):
            self.create_subscription(Twist,f'/robot{i+1}/cmd_vel_raw',lambda m,i=i:self.commands.__setitem__(i,(time.monotonic(),m)),1)
        self.create_subscription(String,'/disaster/sim_poses',self.pose,1)
        self.create_subscription(OccupancyGrid,'/disaster/observed_map',lambda m:setattr(self,'grid',m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.status=self.create_publisher(String,'/disaster/peer_guard',1)
        self.warning = self.create_publisher(Bool, '/disaster/bubble_warning', 1)
        self.create_timer(.1,self.tick);self.last_status=0
    def crossings(self, msg):
        self.crossing_pairs = json.loads(msg.data).get('crossing_pairs', [])
        self.crossing_at = time.monotonic()

    def pose(self,m):
        self.robots=json.loads(m.data)['robots'];self.pose_at=time.monotonic()
    def free(self,x,y):
        if self.grid is None:return False
        g=self.grid;res=g.info.resolution
        # Swept disc includes the same robot footprint plus a small margin.
        for dx,dy in [(0,0)]+[(self.radius*math.cos(k*math.pi/4),self.radius*math.sin(k*math.pi/4)) for k in range(8)]:
            ix=int(math.floor((x+dx-g.info.origin.position.x)/res));iy=int(math.floor((y+dy-g.info.origin.position.y)/res))
            if not 0<=ix<g.info.width or not 0<=iy<g.info.height or g.data[iy*g.info.width+ix]!=0:return False
        return True
    def tick(self):
        now=time.monotonic();states=[];risk=False
        if self.merge and now-self.pose_at < .8:
            risk = bool(warning_indices([r['xy'] for r in self.robots]))
        for i,pub in enumerate(self.pubs):
            if i==0 and os.environ.get("COURSE_REAL_DDS")=="1":continue
            out=Twist();state='stale'
            stamp,m=self.commands.get(i,(-1e9,Twist()))
            if now-self.pose_at<.8 and now-stamp<.6 and len(self.robots)==self.n:
                if not self.merge:
                    robot = self.robots[i]
                    intent = [m.linear.x*math.cos(robot['yaw']), m.linear.x*math.sin(robot['yaw'])]
                    risk |= any(cone_risk(robot, peer, intent)
                                for j, peer in enumerate(self.robots) if j != i)
                partners = {j for pair in self.crossing_pairs if i in pair for j in pair if j != i}
                v,w,state=filter_command(i,self.robots,m.linear.x,m.angular.z,self.free,self.separation,
                                         smooth=self.merge, crossing_with=partners if now-self.crossing_at < 1.2 else ())
                out.linear.x=v;out.angular.z=w
            pub.publish(out);states.append(state)
        self.warning.publish(Bool(data=risk))
        if now-self.last_status>.5:
            self.status.publish(String(data=json.dumps(states)));self.last_status=now

def main():
    rclpy.init();node=PeerGuard()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():
            for pub in node.pubs[int(os.environ.get("COURSE_REAL_DDS")=="1"):]:pub.publish(Twist())
        node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
