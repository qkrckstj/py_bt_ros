"""Apply the existing fusion rule in the original static YOLO validation loop."""
import json
import os
from pathlib import Path

from rubble_fusion import Detection, fuse

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'training/rubble'
os.environ.setdefault('YOLO_CONFIG_DIR', str(OUT / 'settings'))
os.environ.setdefault('MPLCONFIGDIR', str(OUT / 'matplotlib'))

import torch
from ultralytics import YOLO
from ultralytics.models.yolo.detect import DetectionValidator


def candidates(pred):
    return [Detection(int(label), box, float(score)) for label, box, score in zip(
        pred['cls'], pred['bboxes'].cpu().numpy(), pred['conf'], strict=True) if score >= .30]


def main():
    torch.set_num_threads(4)
    base = YOLO(str(OUT / 'runs/rubble2/weights/best.pt'))
    tuned = YOLO(str(OUT / 'moving/runs/rubble2/weights/best.pt'))
    tuned.model.float().eval()
    assert base.names == tuned.names == {0: 'small_rubble', 1: 'large_rubble'}
    rule = json.loads((OUT / 'moving/fusion_results.json').read_text())['thresholds']

    class FusionValidator(DetectionValidator):
        def preprocess(self, batch):
            batch = super().preprocess(batch)
            self.images = batch['img']
            return batch

        def postprocess(self, preds):
            first = super().postprocess(preds)
            second = super().postprocess(tuned.model(self.images.float()))
            merged = []
            for a, b in zip(first, second, strict=True):
                result = fuse(candidates(a), candidates(b), **rule)
                merged.append({
                    'bboxes': torch.as_tensor([d.box.tolist() for d in result], device=self.device).reshape(-1, 4),
                    'cls': torch.tensor([d.label for d in result], device=self.device),
                    'conf': torch.tensor([d.score for d in result], device=self.device),
                    'extra': a['extra'][:0],
                })
            return merged

    common = dict(data=str(OUT / 'data.yaml'), split='test', imgsz=320, device='cpu',
                  workers=0, plots=False, project=str(OUT / 'runs'))
    results = {}
    for name, validator in [('baseline', DetectionValidator), ('fusion', FusionValidator)]:
        metrics = base.val(validator=validator, name='static_' + name, **common)
        results[name] = {'metrics': metrics.results_dict, 'classes': {
            base.names[idx]: dict(zip(('precision','recall','AP50','AP50-95'),metrics.class_result(i)))
            for i, idx in enumerate(metrics.box.ap_class_index)}}
    (OUT / 'static_fusion_results.json').write_text(json.dumps(
        {'images':55, 'thresholds':rule, 'results':results},indent=2)+'\n')
    print(json.dumps(results,indent=2))


if __name__ == '__main__':
    main()
