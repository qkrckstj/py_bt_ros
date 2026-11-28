"""Publish confirmed detections from the simulated fleet's RGB cameras."""
import json
import os
from pathlib import Path
import sys

os.environ.setdefault('YOLO_CONFIG_DIR', str(Path(__file__).parent / 'runtime/yolo'))

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
import torch
from ultralytics import YOLO

from .yolo_trigger import Confirmation, THRESHOLDS


class Detector(Node):
    def __init__(self, weights, robots):
        super().__init__('disaster_yolo')
        self.model = YOLO(weights)
        if set(self.model.names.values()) != set(THRESHOLDS):
            raise ValueError('Expected the small rubble, large rubble and fallen tree model')
        self.publisher = self.create_publisher(String, '/disaster/yolo_confirmed', 10)
        self.tracks = [Confirmation() for _ in range(robots)]
        self.pending = {}
        for robot in range(robots):
            self.create_subscription(Image, f'/robot{robot+1}/disaster_rgb',
                                     lambda msg, i=robot: self.pending.__setitem__(i, msg),
                                     qos_profile_sensor_data)
        self.create_timer(.12, self.process)

    def process(self):
        pending, self.pending = self.pending, {}
        for robot, msg in pending.items():
            bgr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 4)[:, :, :3].copy()
            result = self.model.predict(bgr, imgsz=320, conf=min(THRESHOLDS.values()),
                                        device='cpu', verbose=False)[0]
            boxes = [(self.model.names[int(i)], tuple(box), float(score))
                     for i, box, score in zip(result.boxes.cls.tolist(),
                                              result.boxes.xyxyn.tolist(),
                                              result.boxes.conf.tolist(), strict=True)]
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            for kind, box in self.tracks[robot].update(stamp, boxes):
                center = (box[0] + box[2]) / 2
                self.publisher.publish(String(data=json.dumps(
                    dict(robot=robot, kind=kind, stamp=stamp, center=center))))


def main():
    weights, count = sys.argv[1:]
    torch.set_num_threads(3)
    rclpy.init(args=[])
    node = Detector(weights, int(count))
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
