"""Compare old and new detectors on the same latest-world test images."""
import argparse
import json
from pathlib import Path

import numpy as np

from rubble_fusion import decode, iou

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'training/rubble_tree'
NAMES = ('small_rubble', 'large_rubble', 'fallen_tree')


def predict(path, split):
    from ultralytics import YOLO
    model = YOLO(str(path))
    images = sorted((OUT / 'dataset/images' / split).glob('*.jpg'))
    labels = OUT / 'dataset/labels' / split
    for image, prediction in zip(images, model.predict(
            [str(p) for p in images], conf=.2, imgsz=320, device='cpu',
            batch=16, stream=True, verbose=False), strict=True):
        truth = []
        for line in (labels / (image.stem + '.txt')).read_text().splitlines():
            cls, x, y, w, h = map(float, line.split())
            truth.append((NAMES[int(cls)], np.array([x-w/2, y-h/2, x+w/2, y+h/2])))
        yield truth, [(model.names[d.label], d) for d in decode(prediction)]


def metrics(frames, name, threshold):
    correct = predicted = actual = 0
    for truth, detections in frames:
        unmatched = [box for label, box in truth if label == name]
        actual += len(unmatched)
        for label, d in sorted(detections, key=lambda item: -item[1].score):
            if label != name or d.score < threshold:
                continue
            predicted += 1
            overlaps = [iou(d.box, box) for box in unmatched]
            if overlaps and max(overlaps) >= .5:
                unmatched.pop(int(np.argmax(overlaps)))
                correct += 1
    return dict(tp=correct, fp=predicted-correct, fn=actual-correct,
                precision=correct/predicted if predicted else 0,
                recall=correct/actual if actual else 0)


def main():
    import torch
    torch.set_num_threads(4)
    p = argparse.ArgumentParser()
    p.add_argument('new', type=Path)
    p.add_argument('old_small', type=Path)
    p.add_argument('old_large', type=Path)
    args = p.parse_args()
    validation = list(predict(args.new, 'val'))
    test = list(predict(args.new, 'test'))
    thresholds = {}
    for name in NAMES:
        points = [(t, metrics(validation, name, t)) for t in (.25,.35,.45,.55,.65,.75)]
        threshold, _ = max(points, key=lambda p: (
            p[1]['recall'] >= .9, p[1]['precision'] if p[1]['recall'] >= .9 else p[1]['recall'],
            p[1]['recall'], -p[0]))
        thresholds[name] = threshold
    report = dict(images=len(test), thresholds=thresholds,
                  new_fixed={n: metrics(test, n, .35) for n in NAMES},
                  new_calibrated={n: metrics(test,n,t) for n,t in thresholds.items()},
                  previous_fixed={
                      n: metrics(list(predict(path, 'test')), n, .35)
                      for n, path in zip(NAMES, (args.old_small,args.old_large))})
    (OUT / 'precision_comparison.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
