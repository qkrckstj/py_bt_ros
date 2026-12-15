"""Fuse scans at their acquisition TF. The real Nav2 stack retains its wall clock."""
import json
import math
import os
from collections import deque
import time
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.clock import Clock, ClockType
from tf2_ros import Buffer, TransformListener, TransformException
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def planar(t):
    p,q=t.transform.translation,t.transform.rotation
    return (p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))


class ScanInput:
    def __init__(self,node,real):
        self.node=node
        self.real=real
        self.buffer=Buffer()
        self.listener=TransformListener(self.buffer,node)
        self.last=[-math.inf,-math.inf]
        self.pose=None
        self.wall=Clock(clock_type=ClockType.SYSTEM_TIME)
        self.pending=[deque(maxlen=10),deque(maxlen=10)]
        self.real_base=os.getenv('COURSE_REAL_BASE','base_link')
        for i in range(2):
            topic=os.getenv('COURSE_REAL_SCAN','/scan') if real and i==0 else f'/robot{i+1}/scan'
            node.create_subscription(LaserScan,topic,
                                     lambda msg,i=i:self.pending[i].append(msg),qos_profile_sensor_data)
        node.create_timer(.1,self.update)

    def update(self):
        for i,queue in enumerate(self.pending):
            clock=self.wall if self.real and i==0 else self.node.get_clock()
            # Scan and timer both run at 10 Hz. Drain expired startup scans in
            # one tick, or an old scan without a TF can keep the queue stuck.
            while queue:
                msg=queue[0]
                stamp=Time.from_msg(msg.header.stamp)
                age=(clock.now().nanoseconds-stamp.nanoseconds)/1e9
                if not -.1<=age<=.8:
                    queue.popleft()
                    continue
                try:
                    laser=planar(self.buffer.lookup_transform('map',msg.header.frame_id,stamp))
                    base=planar(self.buffer.lookup_transform('map',self.real_base if self.real and i==0 else f'robot{i+1}/base_link',stamp))
                except TransformException:
                    if len(queue)==1:break
                    queue.popleft()
                    continue
                queue.popleft()
                self.fuse(i,msg,stamp,laser,base)
                break
        if self.node.get_clock().now().nanoseconds/1e9-self.node.perception_at>=.5:
            self.node.perception_at=self.node.get_clock().now().nanoseconds/1e9
            self.node.publish_map()

    def fuse(self,i,msg,stamp,laser,base):
        peer=self.node.engine.robots[1-i]
        peer_stamp=self.last[0] if self.real and i==1 else self.node.last_pose
        peer_xy=peer['xy'] if peer['ready'] and time.monotonic()-peer_stamp<.5 else None
        self.node.grid.scan(laser,msg.ranges,msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max,
                            peer_xy=peer_xy, robot_id=i)
        self.last[i]=time.monotonic()
        if self.real and i==0:
            speed=0.
            if self.pose and stamp.nanoseconds>self.pose[0]:
                speed=math.dist(base[:2],self.pose[1][:2])*1e9/(stamp.nanoseconds-self.pose[0])
            self.pose=(stamp.nanoseconds,base)
            self.node.engine.pose(0,base[:2],base[2],speed)
            self.node.physical_pub.publish(String(data=json.dumps(dict(valid=True,pose=base))))
