"""Train YOLO11n on the Webots captures and evaluate the held-out test views."""
import argparse
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent
from run_capture import CLASSES, OUTPUT, RUBBLE_ONLY, LARGE_ONLY, RUBBLE_TREE

OUT = Path(os.environ.get('DISASTER_TRAIN_OUTPUT', OUTPUT))
os.environ.setdefault('YOLO_CONFIG_DIR', str(OUT / 'settings'))
os.environ.setdefault('MPLCONFIGDIR', str(OUT / 'matplotlib'))

import torch
from ultralytics import YOLO



def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('weights', type=Path)
    parser.add_argument('--epochs', type=int, default=20)
    args = parser.parse_args()
    dataset = OUT / 'dataset'
    for split in ('train', 'val', 'test'):
        counts = set()
        for label in (dataset / 'labels' / split).glob('*.txt'):
            counts.update(int(line.split()[0]) for line in label.read_text().splitlines() if line)
        if counts != set(range(len(CLASSES))):
            parser.error(f'Missing class labels in {split}. Collect the dataset first.')
    config = OUT / 'data.yaml'
    config.write_text(f'path: {json.dumps(str(dataset))}\ntrain: images/train\n'
                      f'val: images/val\ntest: images/test\nnames: {json.dumps(list(CLASSES))}\n')
    torch.set_num_threads(5)
    model = YOLO(str(args.weights.resolve(strict=True)))
    run_name = 'large_column' if LARGE_ONLY else ('rubble2' if RUBBLE_ONLY else 'disaster6')
    if RUBBLE_TREE:
        run_name = 'rubble_tree'
    training = model.train(data=str(config), epochs=args.epochs, imgsz=320, batch=16,
                           device='cpu', workers=0, freeze=10, amp=False,
                           project=str(OUT / 'runs'), name=run_name, seed=41,
                           patience=7, plots=True, close_mosaic=5)
    best = training.save_dir / 'weights/best.pt'
    metrics = YOLO(str(best)).val(data=str(config), split='test', device='cpu',
                                 imgsz=320, workers=0, project=str(OUT / 'runs'),
                                 name=run_name + '_test', plots=True)
    result = {'model': str(best.relative_to(ROOT)), 'metrics': metrics.results_dict,
              'classes': {name: {'precision': p, 'recall': r, 'mAP50': ap50,
                                 'mAP50-95': ap}
                          for idx, name in enumerate(CLASSES)
                          for p, r, ap50, ap in [metrics.class_result(idx)]}}
    (OUT / 'test_metrics.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()
