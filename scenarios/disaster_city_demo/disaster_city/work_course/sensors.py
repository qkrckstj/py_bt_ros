"""Track the real pose and fuse scans at their acquisition timestamps."""

import json
import math
import os
import time
from collections import deque

from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def planar(transform):
    p = transform.transform.translation
    q = transform.transform.rotation
    return (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def read_real_pose(buffer, frame, now):
    try:
        transform = buffer.lookup_transform('map', frame, Time())
    except TransformException:
        return None, f'실물 map → {frame} TF 없음.'
    stamp = Time.from_msg(transform.header.stamp).nanoseconds
    age = (now.nanoseconds - stamp) / 1e9
    pose = planar(transform)
    if stamp == 0 or not -.1 <= age <= 1.:
        return None, f'실물 map → {frame} TF 시각이 최신이 아닙니다 ({age:.2f}초).'
    if not all(math.isfinite(value) for value in pose):
        return None, f'실물 map → {frame} TF의 자세 값이 유효하지 않습니다.'
    return (stamp, pose), ''


class ScanInput:
    def __init__(self, node, real, track_real_pose=False):
        self.node = node
        self.real = real
        self.track_real_pose = track_real_pose
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        count = len(node.engine.robots)
        self.last = [-math.inf]*count
        self.received = [-math.inf]*count
        self.scan_error = ['']*count
        self.pose = None
        self.last_real_tf = -math.inf
        self.wall = Clock(clock_type=ClockType.SYSTEM_TIME)
        self.pending = [deque(maxlen=10) for _ in range(count)]
        self.real_base = os.getenv('COURSE_REAL_BASE', 'base_link')
        self.real_pose_problem = f'실물 map → {self.real_base} TF 없음.'
        self.topics = [f'/robot{i+1}/scan' for i in range(count)]
        if real:
            self.topics[0] = os.getenv('COURSE_REAL_SCAN', '/scan')
        for i, topic in enumerate(self.topics):
            node.create_subscription(LaserScan, topic, lambda msg, i=i: self.receive(i, msg),
                                     qos_profile_sensor_data)
        node.create_timer(.1, self.update)

    def receive(self, i, msg):
        self.received[i] = time.monotonic()
        self.pending[i].append(msg)

    def latest_real_pose(self):
        return read_real_pose(self.buffer, self.real_base, self.wall.now())

    def update(self):
        if self.track_real_pose:
            reading, self.real_pose_problem = self.latest_real_pose()
            if reading is not None:
                self.publish_pose(*reading)
        for i, queue in enumerate(self.pending):
            clock = self.wall if self.real and i == 0 else self.node.get_clock()
            base_frame = self.real_base if self.real and i == 0 else f'robot{i + 1}/base_link'
            # Drain expired scans so a startup scan without a transform cannot stick.
            while queue:
                msg = queue[0]
                stamp = Time.from_msg(msg.header.stamp)
                age = (clock.now().nanoseconds - stamp.nanoseconds) / 1e9
                if not -.1 <= age <= .8:
                    queue.popleft()
                    self.scan_error[i] = f'{self.topics[i]} 취득 시각 범위 초과 ({age:.2f}초).'
                    continue
                frame = msg.header.frame_id
                try:
                    laser = planar(self.buffer.lookup_transform('map', frame, stamp))
                    frame = base_frame
                    base = planar(self.buffer.lookup_transform('map', frame, stamp))
                except TransformException:
                    self.scan_error[i] = f'{self.topics[i]} 취득 시각의 map → {frame} TF 없음.'
                    if len(queue) == 1:
                        break
                    queue.popleft()
                    continue
                queue.popleft()
                self.scan_error[i] = ''
                self.fuse(i, msg, stamp, laser, base)
                break
        now = self.node.get_clock().now().nanoseconds / 1e9
        if now - self.node.perception_at >= .5:
            self.node.perception_at = now
            self.node.publish_map()

    def publish_pose(self, stamp, base):
        now = time.monotonic()
        self.last_real_tf = now
        if self.pose is None or stamp > self.pose[0]:
            speed = (math.dist(base[:2], self.pose[1][:2]) * 1e9 / (stamp - self.pose[0])
                     if self.pose else 0.)
            self.pose = (stamp, base)
            self.node.engine.pose(0, base[:2], base[2], speed)
        self.node.physical_pub.publish(String(data=json.dumps(dict(valid=True, pose=base))))

    def fuse(self, i, msg, stamp, laser, base):
        peers = []
        for j, peer in enumerate(self.node.engine.robots):
            peer_stamp = self.last[0] if self.real and j == 0 else self.node.last_pose
            if i != j and peer['ready'] and time.monotonic() - peer_stamp < .5:
                peers.append(peer['xy'])
        self.node.grid.scan(laser, msg.ranges, msg.angle_min, msg.angle_increment,
                            msg.range_min, msg.range_max, peers=peers, robot_id=i)
        self.last[i] = time.monotonic()
        if self.real and i == 0 and not self.track_real_pose:
            self.publish_pose(stamp.nanoseconds, base)
