"""Select thresholds on validation routes, then evaluate unchanged test routes."""
import argparse
import itertools
import json
import os
from pathlib import Path

from rubble_fusion import Confirmation, decode, fuse, iou

OUTPUT = Path(__file__).resolve().parent / 'training/rubble/moving'
os.environ.setdefault('YOLO_CONFIG_DIR', str(OUTPUT / 'settings'))

import numpy as np
import torch
from ultralytics import YOLO


def gather(routes, models):
    dataset = OUTPUT / 'dataset'
    for route in routes:
        split = route['split']
        sources = [str(dataset / 'images' / split / (f['id'] + '.jpg')) for f in route['frames']]
        preds = [[decode(r) for r in model.predict(
            sources, device='cpu', imgsz=320, conf=.12, batch=16, verbose=False, stream=True)]
            for model in models]
        frames = []
        for frame, a, b in zip(route['frames'], *preds, strict=True):
            truth = {}
            path = dataset / 'labels' / split / (frame['id'] + '.txt')
            for row in path.read_text().splitlines():
                c,x,y,w,h = map(float, row.split())
                truth[int(c)] = np.array([x-w/2,y-h/2,x+w/2,y+h/2])
            frames.append((frame, truth, a, b))
        yield route, frames


def measure(data, detector):
    summary = {key: dict(routes=0, discovered=0, visible=0, matched=0,
                         raw_false_frames=0, confirmed_false_frames=0, details=[])
               for key in ('small_rubble', 'large_rubble')}
    for route, frames in data:
        stats = summary[route['target']]
        stats['routes'] += 1
        first = None
        key = route['class']
        confirmation = Confirmation()
        for frame, truth, a, b in frames:
            raw = detector(a, b)
            confirmed = confirmation.update(raw)
            def correct(d):
                return d.label in truth and iou(d.box, truth[d.label]) >= .5

            stats['visible'] += key in truth
            stats['matched'] += any(d.label == key and correct(d) for d in raw)
            stats['raw_false_frames'] += any(not correct(d) for d in raw)
            stats['confirmed_false_frames'] += any(not correct(d) for d in confirmed)
            if first is None and any(d.label == key and correct(d) for d in confirmed):
                first = {k: frame[k] for k in ('t_s', 'distance_m')}
        stats['discovered'] += first is not None
        stats['details'].append({'route':route['route'], 'first_confirmed':first})
    return summary


def total(summary, field):
    return sum(entry[field] for entry in summary.values())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('base', type=Path)
    parser.add_argument('tuned', type=Path)
    args = parser.parse_args()
    torch.set_num_threads(4)
    routes = json.loads((OUTPUT / 'dataset/routes.json').read_text())
    models = [YOLO(str(args.base)), YOLO(str(args.tuned))]
    val = list(gather((r for r in routes if r['split'] == 'val'), models))
    def base(a, b):
        return [d for d in a if d.score >= .35]

    val_base = measure(val, base)
    def rank(item):
        _, result = item
        excess = max(0, total(result,'confirmed_false_frames') - total(val_base,'confirmed_false_frames'))
        return (total(result,'discovered'), -excess, total(result,'matched'),
                -total(result,'confirmed_false_frames'), -total(result,'raw_false_frames'))

    options = [(pair, measure(val, lambda a,b: fuse(a,b,*pair)))
               for pair in itertools.product((.18,.24,.30,.35), (.45,.55,.65,.75))]
    thresholds, val_fused = max(options, key=rank)
    test = list(gather((r for r in routes if r['split'] == 'test'), models))
    report = dict(thresholds=dict(zip(('agreement','solo'),thresholds)),
                  validation={'base':val_base,'fusion':val_fused},
                  test={'base':measure(test,base),
                        'tuned':measure(test,lambda a,b:[d for d in b if d.score >= .35]),
                        'fusion':measure(test,lambda a,b:fuse(a,b,*thresholds))})
    (OUTPUT / 'fusion_results.json').write_text(json.dumps(report,indent=2)+'\n')
    print(report['thresholds'])
    for model, groups in report['test'].items():
        for target, stats in groups.items():
            print(model,target,{k:v for k,v in stats.items() if k!='details'})


if __name__ == '__main__':
    main()
