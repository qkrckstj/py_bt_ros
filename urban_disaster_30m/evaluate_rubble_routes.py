"""Measure route-level discoveries using labeled Webots moving-camera frames."""
import argparse
import json
import os
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT / 'training/rubble/moving'
os.environ.setdefault('YOLO_CONFIG_DIR', str(OUTPUT / 'settings'))

import torch
from ultralytics import YOLO


def overlap(box, candidates):
    lo = np.maximum(box[:2], candidates[:, :2])
    hi = np.minimum(box[2:], candidates[:, 2:])
    intersection = np.prod(np.maximum(hi - lo, 0), axis=1)
    return intersection / (np.prod(box[2:] - box[:2])
                           + np.prod(candidates[:, 2:] - candidates[:, :2], axis=1)
                           - intersection)


def evaluate(weights):
    dataset = OUTPUT / 'dataset'
    routes = json.loads((dataset / 'routes.json').read_text())
    model = YOLO(str(weights))
    results = []
    for route in routes:
        if route['split'] != 'test':
            continue
        frames = route['frames']
        sources = [str(dataset / 'images/test' / (f['id'] + '.jpg')) for f in frames]
        predictions = model.predict(sources, device='cpu', imgsz=320, conf=.35,
                                    batch=16, verbose=False, stream=True)
        summary = dict(route=route['route'], target=route['target'],
                       frames=len(frames), visible=0, matched=0,
                       false_detection_frames=0, first_confirmed=None)
        streak = 0
        for frame, prediction in zip(frames, predictions, strict=True):
            rows = (dataset / 'labels/test' / (frame['id'] + '.txt')).read_text().splitlines()
            truth = {}
            for row in rows:
                i,x,y,w,h = map(float,row.split())
                truth[int(i)] = np.array([x-w/2,y-h/2,x+w/2,y+h/2])
            valid = set()
            false = False
            for box, i in zip(prediction.boxes.xyxyn.cpu().numpy(),
                              prediction.boxes.cls.cpu().numpy().astype(int)):
                if i in truth and overlap(truth[i], box[None,:])[0] >= .5 and i not in valid:
                    valid.add(i)
                else:
                    false = True
            key = route['class']
            summary['visible'] += key in truth
            summary['matched'] += key in valid
            summary['false_detection_frames'] += false
            streak = streak + 1 if key in valid else 0
            if streak >= 2 and summary['first_confirmed'] is None:
                summary['first_confirmed'] = {k: frame[k] for k in ('t_s','distance_m')}
        results.append(summary)
    return results


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('weights', type=Path, nargs='+')
    args = parser.parse_args()
    torch.set_num_threads(4)
    outcomes = {str(w): evaluate(w) for w in args.weights}
    report = OUTPUT / os.environ.get('RUBBLE_ROUTE_REPORT', 'route_results.json' if len(args.weights) > 1 else 'single_route_results.json')
    report.write_text(json.dumps(outcomes, indent=2) + '\n')
    for weight, runs in outcomes.items():
        for target in ('small_rubble', 'large_rubble'):
            group = [run for run in runs if run['target'] == target]
            print(weight, target,
                  sum(r['first_confirmed'] is not None for r in group), '/', len(group),
                  'matched', sum(r['matched'] for r in group), '/', sum(r['visible'] for r in group),
                  'false frames', sum(r['false_detection_frames'] for r in group),
                  '/', sum(r['frames'] for r in group), flush=True)


if __name__ == '__main__':
    main()
