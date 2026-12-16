"""Capture the real robot pose before building the phase-two Webots world."""

import math
import os
import sys
import time
from collections import deque

import rclpy
import yaml
from nav2_msgs.srv import SetInitialPose
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .door_localization import DoorLocalization
from .profile import ASSETS, DOOR_START, DOOR_YAW, FOLLOWER_START, build
from .sensors import planar, read_real_pose


class PrepareMixed(Node):
    def __init__(self, *, merge=False):
        self.merge = merge
        super().__init__('work_course_prepare_mixed')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.wall = Clock(clock_type=ClockType.SYSTEM_TIME)
        self.base = os.getenv('COURSE_REAL_BASE', 'base_link')
        self.scan_topic = os.getenv('COURSE_REAL_SCAN', '/scan')
        self.create_subscription(LaserScan, self.scan_topic, self.scan, qos_profile_sensor_data)
        self.amcl = self.create_client(
            SetInitialPose, os.getenv('COURSE_REAL_INITIAL_POSE_SERVICE', '/set_initial_pose'))
        self.matcher = None
        self.frames = deque(maxlen=12)
        self.signature = None
        self.last_scan = None
        self.seed_request = None
        self.localization_note = ''

    def scan(self, msg):
        self.last_scan = time.monotonic()
        signature = (msg.header.frame_id, msg.angle_min, msg.angle_increment, len(msg.ranges))
        if signature != self.signature:
            self.signature = signature
            self.frames.clear()
        stamp = Time.from_msg(msg.header.stamp)
        age = (self.wall.now().nanoseconds - stamp.nanoseconds) / 1e9
        if -.1 <= age <= .8 and (not self.frames or stamp > self.frames[-1][0]):
            self.frames.append((stamp, tuple(msg.ranges)))

    def initialize_amcl(self):
        # A running localization stack supplying valid TF takes precedence.
        if self.buffer.can_transform('map', self.base, Time()):
            return
        if self.seed_request is not None or not self.amcl.service_is_ready():
            return
        if len(self.frames) < self.frames.maxlen:
            return
        frame, angle_min, increment, _ = self.signature
        stamp = self.frames[-1][0]
        try:
            mount = planar(self.buffer.lookup_transform(self.base, frame, stamp))
        except TransformException:
            if (self.base, frame) != ('base_link', 'laser_link'):
                self.localization_note = '실물 차체에서 LiDAR까지의 TF 없음'
                return
            # WEGO four-wheel differential LIMO fixed laser joint.
            mount = (.103, 0., 0.)
        if self.matcher is None:
            reference = ASSETS / 'map.yaml'
            starts = (DOOR_START, FOLLOWER_START)
            if self.merge:
                from .profile import OUTPUT
                from .gate import LEAD_START
                reference = OUTPUT.parent / 'paired_room/gate.yaml'
                starts = (LEAD_START,)
            meta = yaml.safe_load(reference.read_text())
            self.matcher = DoorLocalization(
                reference.parent / meta['image'], meta['origin'], meta['resolution'],
                starts, math.pi if self.merge else DOOR_YAW)
        pose, report = self.matcher.estimate(
            [ranges for _, ranges in self.frames], angle_min, increment, mount)
        self.frames.clear()
        if pose is None:
            self.localization_note = ('AMCL 초기 자세 후보가 여러 개입니다.' if report['state'] == 'ambiguous'
                                      else 'AMCL 초기화에 필요한 LiDAR 관측이 부족합니다.')
            return
        # Receive any TF that arrived while matching before resetting AMCL.
        rclpy.spin_once(self, timeout_sec=0.)
        if self.buffer.can_transform('map', self.base, Time()):
            return
        x, y, yaw = pose
        request = SetInitialPose.Request()
        initial = request.pose
        initial.header.frame_id = 'map'
        initial.header.stamp = stamp.to_msg()
        initial.pose.pose.position.x = x
        initial.pose.pose.position.y = y
        initial.pose.pose.orientation.z = math.sin(yaw / 2)
        initial.pose.pose.orientation.w = math.cos(yaw / 2)
        initial.pose.covariance[0] = initial.pose.covariance[7] = .08**2
        initial.pose.covariance[35] = math.radians(8)**2
        self.seed_request = self.amcl.call_async(request)
        self.localization_note = 'AMCL에 초기 자세를 보냈으며 지도 TF를 기다리는 중입니다.'

    def capture(self, timeout):
        deadline = time.monotonic() + timeout
        problem = ''
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
            reading, problem = read_real_pose(self.buffer, self.base, self.wall.now())
            if reading is not None:
                return reading[1]
            self.initialize_amcl()
        if self.last_scan is None or time.monotonic() - self.last_scan > 1.:
            problem += f' 실물 {self.scan_topic} 미수신.'
        elif self.localization_note:
            problem += f' {self.localization_note}'
        elif not self.amcl.service_is_ready():
            problem += ' 실물 AMCL 초기 자세 서비스 미연결.'
        raise RuntimeError(problem)


def main():
    rclpy.init()
    node = PrepareMixed()
    try:
        node.get_logger().info(f'실물 map → {node.base} TF를 받아 Webots와 RViz의 시작 자세로 사용합니다.')
        pose = node.capture(float(os.getenv('COURSE_PREPARE_TIMEOUT', '30')))
        cfg = build(real=True, phase2=True, prepared_pose=pose)
        node.get_logger().info(
            f'실물 출발 자세 x={pose[0]:.3f}, y={pose[1]:.3f}, yaw={math.degrees(pose[2]):.1f}°. '
            f'가상 리모 대기 위치 {cfg["starts"][1]}.')
    except (RuntimeError, ValueError) as error:
        print(f'2단계 mixed 준비 실패. {error}', file=sys.stderr)
        raise SystemExit(1) from None
    except (KeyboardInterrupt, ExternalShutdownException):
        raise SystemExit(130) from None
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
