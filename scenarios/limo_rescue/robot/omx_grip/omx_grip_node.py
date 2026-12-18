#!/usr/bin/env python3
"""Read-only OMX grip estimator. No command publishers or BT dependencies."""
from collections import deque
from pathlib import Path
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import String

HERE = Path(__file__).resolve().parent
LABELS = ('사람 잡음', '문손잡이 잡음', '소방포 잡음')
WAIT = '판단 보류'
EMPTY = '미파지'
STALE = '입력 대기'


class WristModel:
    """YOLO11 features compared with closed-grip and approach examples."""
    def __init__(self):
        cv2.setNumThreads(2)
        self.net = cv2.dnn.readNetFromONNX(str(HERE / 'wrist_features.onnx'))
        with np.load(HERE / 'references.npz', allow_pickle=False) as db:
            self.refs = [db['bank'][db['labels'] == i] for i in range(4)]

    def extract(self, image):
        blob = cv2.dnn.blobFromImage(image, 1/255., (256, 192), swapRB=True)
        self.net.setInput(blob)
        feat = self.net.forward()[0].clip(0)
        # Pool each of 128 channels in a 3x4 grid to retain image location.
        x = np.sqrt(feat.reshape(128, 3, 4, 4, 4).mean((2, 4))).ravel()
        return x / max(1e-6, np.linalg.norm(x))

    def classify(self, x):
        # Cosine similarities are not probabilities. Class 3 is background.
        sim = [np.einsum('ij,j->i', ref, x).max() for ref in self.refs]
        first, second = np.argsort(sim)[-2:][::-1]
        if first == 3 or sim[first] < .935 or sim[first]-sim[second] < .008:
            return None
        return int(first)


class Grip:
    def __init__(self):
        self.votes = deque(maxlen=5)
        self.reset()

    def reset(self):
        self.votes.clear()
        self.peak = None
        self.lifted = False

    def joints(self, shoulder, gap):
        self.gap = gap
        if gap >= 26 or gap < 3:
            self.reset()
        elif self.peak is None:
            self.peak = shoulder
        # In these two pickup trajectories, lifting decreases joint2.
        else:
            # A closing gripper can keep descending before the actual lift.
            self.peak = max(self.peak, shoulder)
            if self.peak - shoulder >= 6:
                self.lifted = True

    def update(self, candidate):
        if self.peak is None:
            return EMPTY
        if candidate == 1:
            if not 4 <= self.gap <= 13:
                candidate = None
        elif not self.lifted or not 7 <= self.gap <= 24:
            candidate = None
        self.votes.append(candidate)
        if candidate is not None and self.votes.count(candidate) >= 3:
            return LABELS[candidate]
        return WAIT


class GripNode(Node):
    def __init__(self):
        super().__init__('omx_grip_check')
        self.model = WristModel()
        self.grip = Grip()
        self.frame = None
        self.last_stamp = {}
        self.last_joint = self.last_camera = -math.inf
        self.last_status = None
        self.last_pub = -math.inf
        self.timeout = float(self.declare_parameter('timeout_s', 1.0).value)
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('timeout_s must be positive')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(String, '/omx/grip_status', 1)
        self.create_subscription(CompressedImage, '/camera1/image_raw/compressed', self.camera, qos)
        self.create_subscription(JointState, '/joint_states', self.joint, qos)
        self.create_timer(0.125, self.tick)

    def fresh(self, key, msg):
        # Use local receipt times for liveness, camera timestamps can be offset.
        s = msg.header.stamp
        stamp = s.sec * 10**9 + s.nanosec
        if stamp and stamp == self.last_stamp.get(key):
            return False
        if stamp and stamp < self.last_stamp.get(key, 0):
            self.grip.reset()
            self.frame = None
        self.last_stamp[key] = stamp
        return True

    def joint(self, msg):
        try:
            arm, gap = (math.degrees(msg.position[msg.name.index(k)])
                        for k in ('joint2', 'gripper_joint_1'))
        except (ValueError, IndexError):
            return
        if not math.isfinite(arm) or not math.isfinite(gap) or not self.fresh('joint', msg):
            return
        now = time.monotonic()
        if now - self.last_joint > self.timeout:
            self.grip.reset()
        self.last_joint = now
        self.grip.joints(arm, gap)
        if self.grip.peak is None:
            self.frame = None

    def camera(self, msg):
        if not self.fresh('camera', msg):
            return
        now = time.monotonic()
        if now - self.last_camera > self.timeout and math.isfinite(self.last_camera):
            self.grip.reset()
        self.last_camera = now
        self.frame = msg

    def report(self, status):
        now = time.monotonic()
        changed = status != self.last_status
        if changed or now - self.last_pub >= .5:
            self.pub.publish(String(data=status))
            self.last_pub = now
        if changed:
            self.get_logger().info(status)
            self.last_status = status

    def tick(self):
        if time.monotonic() - min(self.last_joint, self.last_camera) > self.timeout:
            self.grip.reset()
            self.frame = None
            self.report(STALE)
            return
        if self.grip.peak is None:
            self.report(EMPTY)
            return
        if self.frame is None:
            return
        msg, self.frame = self.frame, None
        try:
            im = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if im is None:
                raise ValueError('invalid camera frame')
            candidate = self.model.classify(self.model.extract(im))
        except (cv2.error, ValueError) as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
            self.grip.votes.clear()
            self.report(WAIT)
            return
        self.report(self.grip.update(candidate))


def main():
    rclpy.init()
    node = GripNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
