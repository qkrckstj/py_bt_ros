"""Evaluate all candidate demo detectors using the same frames and confirmation."""
import json
from time import perf_counter

from compare_rubble_fusion import OUTPUT, gather, measure, total
from rubble_fusion import fuse
import torch
from ultralytics import YOLO


def main():
    torch.set_num_threads(4)
    weights = {
        'static': OUTPUT.parent / 'runs/rubble2/weights/best.pt',
        'moving': OUTPUT / 'runs/rubble2/weights/best.pt',
        'joint': OUTPUT.parent / 'joint/runs/rubble2/weights/best.pt',
    }
    routes = json.loads((OUTPUT / 'dataset/routes.json').read_text())
    routes = [r for r in routes if r['split'] == 'test']
    rule = json.loads((OUTPUT / 'fusion_results.json').read_text())['thresholds']
    models = {key: YOLO(str(path)) for key, path in weights.items()}
    start = perf_counter()
    original = list(gather(routes, [models['static'], models['moving']]))
    joint = list(gather(routes, [models['joint'], models['static']]))
    results = {
        'static': measure(original, lambda a, b: [d for d in a if d.score >= .35]),
        'moving': measure(original, lambda a, b: [d for d in b if d.score >= .35]),
        'joint': measure(joint, lambda a, b: [d for d in a if d.score >= .35]),
        'fusion': measure(original, lambda a, b: fuse(a, b, **rule)),
    }
    report = OUTPUT / 'demo_comparison.json'
    report.write_text(json.dumps(results, indent=2) + '\n')
    for model, stats in results.items():
        print(model, *(total(stats, field) for field in (
            'discovered', 'routes', 'matched', 'visible', 'confirmed_false_frames')))
        for target, values in stats.items():
            print(' ', target, values['matched'], values['confirmed_false_frames'])
    print(f'Evaluation wall time: {perf_counter()-start:.1f}s')


if __name__ == '__main__':
    main()
