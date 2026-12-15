"""Publish confirmed detections from the simulated fleet's RGB cameras."""
import json
import os
from pathlib import Path
import argparse

os.environ.setdefault('YOLO_CONFIG_DIR', str(Path(__file__).parent / 'runtime/yolo'))

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
import torch
from ultralytics import YOLO

from .yolo_trigger import Confirmation, THRESHOLDS


FACILITIES = {'fire', 'electrical_box', 'hydrant', 'sinkhole'}
SINKHOLE_CONFIDENCE = .24


class DisasterModels:
    def __init__(self, weights, facilities=None, sinkhole=None):
        self.primary = YOLO(weights)
        if set(self.primary.names.values()) != set(THRESHOLDS):
            raise ValueError('Expected the small rubble, large rubble and fallen tree model')
        self.facilities = YOLO(facilities) if facilities else None
        self.sinkhole = YOLO(sinkhole) if sinkhole else None
        if self.sinkhole and "sinkhole" not in self.sinkhole.names.values():
            raise ValueError("Sinkhole model is missing the sinkhole class")
        if self.facilities and not FACILITIES <= set(self.facilities.names.values()):
            raise ValueError('Facility model is missing required classes')

    @staticmethod
    def predict(model, bgr, confidence=.35, imgsz=320):
        result = model.predict(bgr, imgsz=imgsz, conf=confidence, device='cpu', verbose=False)[0]
        return [(model.names[int(i)], tuple(box), float(score))
                for i, box, score in zip(result.boxes.cls.tolist(),
                                         result.boxes.xyxyn.tolist(),
                                         result.boxes.conf.tolist(), strict=True)]

    def detect(self, bgr):
        boxes = self.predict(self.primary, bgr)
        if self.facilities:
            classes = FACILITIES - {"sinkhole"} if self.sinkhole else FACILITIES
            boxes.extend(box for box in self.predict(self.facilities, bgr) if box[0] in classes)
        if self.sinkhole:
            boxes.extend(box for box in self.predict(self.sinkhole, bgr, SINKHOLE_CONFIDENCE)
                         if box[0] == "sinkhole")
        return boxes


class CourseModel:
    thresholds = {'person': .5, 'fire': .5}

    def __init__(self, weights):
        self.model = YOLO(weights)
        if set(self.model.names.values()) != set(self.thresholds):
            raise ValueError('Expected the work course person and fire model')

    def detect(self, bgr):
        return DisasterModels.predict(self.model, bgr, min(self.thresholds.values()), imgsz=224)


class Detector(Node):
    def __init__(self, weights, robots, facilities=None, sinkhole=None, *, course=False, first_robot=0):
        super().__init__('disaster_yolo')
        self.models = CourseModel(weights) if course else DisasterModels(weights, facilities, sinkhole)
        self.publisher = self.create_publisher(String, '/disaster/yolo_confirmed', 10)
        thresholds = {**THRESHOLDS, **dict.fromkeys(FACILITIES, .35)}
        if sinkhole:
            thresholds["sinkhole"] = SINKHOLE_CONFIDENCE
        self.tracks = [Confirmation(self.models.thresholds if course else thresholds) for _ in range(robots)]
        self.preview_dir=Path(__file__).parent/'runtime/cameras'
        self.preview_dir.mkdir(exist_ok=True)
        for old in self.preview_dir.glob('robot*.jpg'):
            old.unlink()
        self.pending = {}
        for robot in range(first_robot, robots):
            self.create_subscription(Image, f'/robot{robot+1}/disaster_rgb',
                                     lambda msg, i=robot: self.pending.__setitem__(i, msg),
                                     qos_profile_sensor_data)
        self.create_timer(.12, self.process)

    def process(self):
        pending, self.pending = self.pending, {}
        for robot, msg in pending.items():
            bgr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 4)[:, :, :3].copy()
            boxes = self.models.detect(bgr)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            preview=cv2.resize(bgr,(320,240))
            for kind,box,score in boxes:
                x1,y1,x2,y2=[int(v*(320 if i%2==0 else 240)) for i,v in enumerate(box)]
                cv2.rectangle(preview,(x1,y1),(x2,y2),(80,210,120),1)
                cv2.putText(preview,f'{kind} {score:.2f}',(max(0,x1),max(12,y1-4)),cv2.FONT_HERSHEY_SIMPLEX,.34,(80,240,140),1)
            cv2.putText(preview,f'R{robot+1} | t={stamp:.1f}s',(6,232),cv2.FONT_HERSHEY_SIMPLEX,.38,(255,255,255),1)
            ok,encoded=cv2.imencode('.jpg',preview,[cv2.IMWRITE_JPEG_QUALITY,80])
            if ok:
                temp=self.preview_dir/f'robot{robot+1}.tmp'
                temp.write_bytes(encoded.tobytes());temp.replace(self.preview_dir/f'robot{robot+1}.jpg')
            for kind, box in self.tracks[robot].update(stamp, boxes):
                center = (box[0] + box[2]) / 2
                self.publisher.publish(String(data=json.dumps(
                    dict(robot=robot, kind=kind, stamp=stamp, center=center))))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('weights')
    parser.add_argument('robots', type=int)
    parser.add_argument('facilities', nargs='?')
    parser.add_argument('sinkhole', nargs='?')
    parser.add_argument('--course', action='store_true')
    parser.add_argument('--first-robot', type=int, default=0)
    args = parser.parse_args()
    torch.set_num_threads(3)
    rclpy.init(args=[])
    node = Detector(**vars(args))
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
