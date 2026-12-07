"""Combine overlapping YOLO detections and confirm them across moving frames."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Detection:
    label: int
    box: np.ndarray
    score: float


def iou(a, b):
    intersection = np.prod(np.maximum(np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2]), 0))
    union = np.prod(a[2:] - a[:2]) + np.prod(b[2:] - b[:2]) - intersection
    return float(intersection / union) if union else 0.0


def decode(result):
    return [Detection(int(c), b, float(s)) for c, b, s in zip(
        result.boxes.cls.cpu().numpy(), result.boxes.xyxyn.cpu().numpy(),
        result.boxes.conf.cpu().numpy(), strict=True)]


def fuse(first, second, agreement, solo):
    candidates = [d for d in first + second if d.score >= solo]
    for a in first:
        for b in second:
            if (a.label == b.label and min(a.score, b.score) >= agreement
                    and iou(a.box, b.box) >= .45):
                score = (a.score + b.score) / 2
                candidates.append(Detection(a.label, (a.box*a.score+b.box*b.score)/(2*score), score))
    kept = []
    for d in sorted(candidates, key=lambda item: -item.score):
        if not any(iou(d.box, earlier.box) >= .55 for earlier in kept):
            kept.append(d)
    return kept


class Confirmation:
    """Publish a detection after the same class overlaps the previous frame."""
    def __init__(self):
        self.previous = []

    def update(self, detections):
        confirmed = [d for d in detections if any(
            d.label == p.label and iou(d.box, p.box) >= .25 for p in self.previous)]
        self.previous = detections
        return confirmed
