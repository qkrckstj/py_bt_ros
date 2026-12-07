"""Collect RGB and renderer-derived YOLO boxes from the city world."""
import json
import math
import os
from pathlib import Path
import random
import sys

from controller import Supervisor
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from run_capture import CLASSES, COLORS, RUBBLE_TREE, LARGE_ONLY, MOVING, OUTPUT

OUT = Path(os.environ.get('DISASTER_DATASET', OUTPUT / 'dataset'))
LIMIT = int(os.environ.get('DISASTER_CAPTURE_COUNT', '64'))
tasks = {t['id']: t for t in json.loads((ROOT / 'scenario.json').read_text())['tasks']}
task_names = {'electrical_box': 'electrical'}
targets = {
    name: [tasks[task_names.get(name, name)]['incident_position_m']]
    for name in CLASSES
}
if 'small_rubble' in targets:
    targets['small_rubble'] = [(-9.65, -5.52), (-7.56, -3.07), (-9.65, -.70)]
class_names = list(CLASSES)
grid = np.array(Image.open(ROOT / 'maps/disaster_static.pgm'))[::-1]
sim = Supervisor()
step = int(sim.getBasicTimeStep())
camera = sim.getDevice('dataset_camera')
camera.enable(step)
camera.recognitionEnable(step)
camera.enableRecognitionSegmentation()
rig = sim.getSelf()
position, rotation = (rig.getField(k) for k in ('translation','rotation'))
width, height = camera.getWidth(), camera.getHeight()
palette = np.array(COLORS)[:, ::-1]


def boxes(segmentation):
    lines = []
    visible = set()
    for i, color in enumerate(palette):
        y, x = np.where(np.all(segmentation == color, axis=2))
        if x.size < 45:
            continue
        left, right, top, bottom = x.min(), x.max()+1, y.min(), y.max()+1
        if min(right-left, bottom-top) < 6:
            continue
        lines.append(f'{i} {(left+right)/2/width:.6f} {(top+bottom)/2/height:.6f} '
                     f'{(right-left)/width:.6f} {(bottom-top)/height:.6f}')
        visible.add(i)
    return visible, '\n'.join(lines)


def capture(split, class_id, count, seed):
    rng = random.Random(seed)
    saved = 0
    for _ in range(max(700, count * 40)):
        if saved >= count:
            break
        if class_id < 0 and LARGE_ONLY and saved < count // 2:
            tx, ty = rng.choice([(-9.65, -5.52), (-7.56, -3.07), (-9.65, -.70)])
            sector = rng.randrange(24) * 3 + {'train': 0, 'val': 1, 'test': 2}[split]
            bearing = (sector + rng.uniform(.08, .92)) * math.pi / 36
            radius = rng.uniform(1.3, 4.5)
            x, y = tx + radius * math.cos(bearing), ty + radius * math.sin(bearing)
            yaw = math.atan2(ty-y, tx-x) + rng.uniform(-.18, .18)
        elif class_id < 0 and RUBBLE_TREE and saved < count // 2:
            tx, ty = rng.choice([(-5.04,-7.85),(-10.8,6.24),(10.3,-11.27)])
            angle = rng.uniform(-math.pi, math.pi)
            radius = rng.uniform(2,5)
            x, y = tx+radius*math.cos(angle), ty+radius*math.sin(angle)
            yaw = angle+math.pi+rng.uniform(-.4,.4)
        elif class_id < 0:
            x, y = rng.uniform(-13, 13), rng.uniform(-13, 13)
            yaw = rng.uniform(-math.pi, math.pi)
        else:
            tx, ty = rng.choice(targets[class_names[class_id]])
            # Reserve separate angular sectors for each split.
            bearing = math.floor(rng.uniform(0, 72) / 3) * 3 + {'train': 0, 'val': 1, 'test': 2}[split]
            bearing = (bearing + rng.uniform(.08, .92)) * math.pi / 36
            radius = rng.uniform(2.0 if class_names[class_id] == 'sinkhole' else .85, 7.5 if class_names[class_id] == 'sinkhole' else 4.8)
            x, y = tx + radius*math.cos(bearing), ty+radius*math.sin(bearing)
            yaw = math.atan2(ty-y, tx-x) + rng.uniform(-.32,.32)
        col, row = int((x+15)*20), int((y+15)*20)
        if not 3 <= col < 597 or not 3 <= row < 597 or grid[row-3:row+4,col-3:col+4].min() < 200:
            continue
        position.setSFVec3f([x,y,rng.uniform(.16,.24)])
        rotation.setSFRotation([0,0,1,yaw])
        for _ in range(2):
            if sim.step(step) == -1:
                raise RuntimeError('Webots stopped during capture')
        image = camera.getImage()
        mask = camera.getRecognitionSegmentationImage()
        if not image or not mask:
            continue
        seen, labels = boxes(np.frombuffer(mask,np.uint8).reshape(height,width,4)[:,:,:3])
        if (class_id < 0 and seen) or (class_id >= 0 and class_id not in seen):
            continue
        name = f'{class_id+1}_{saved:04}'
        Image.fromarray(np.frombuffer(image,np.uint8).reshape(height,width,4)[:,:,2::-1]).save(
            OUT / 'images' / split / (name+'.jpg'), quality=92)
        (OUT / 'labels' / split / (name+'.txt')).write_text(labels+'\n' if labels else '')
        saved += 1
    print(f'{split} {class_id}: {saved}/{count}', flush=True)
    return saved


def capture_routes():
    """Sample progressing camera views along independent straight approaches."""
    manifest = []
    speed = .35
    stride = max(1, round(.35 / (step / 1000)))
    frame_distance = speed * stride * step / 1000
    counts = {'train': 7, 'val': 3, 'test': 5}
    for j, (split, count) in enumerate(counts.items()):
        for kind in ('images', 'labels'):
            (OUT / kind / split).mkdir(parents=True, exist_ok=True)
        for class_id, name in enumerate(class_names):
            candidates = []
            for center_idx, (tx, ty) in enumerate(targets[name]):
                for sector in range(j, 72, 3):
                    angle = (sector + .5) * math.pi / 36
                    samples = []
                    for distance in np.arange(6.5, .9, -frame_distance):
                        x, y = tx + distance * math.cos(angle), ty + distance * math.sin(angle)
                        col, row = math.floor((x+15)*20), math.floor((y+15)*20)
                        free = (5 <= col < 595 and 5 <= row < 595
                                and grid[row-5:row+6, col-5:col+6].min() > 200)
                        if free:
                            samples.append((x,y))
                        elif len(samples) >= 18:
                            break
                        else:
                            samples = []
                    if len(samples) >= 18 and math.dist(samples[-1], (tx,ty)) < 4:
                        candidates.append((center_idx, sector, angle, samples))
            chosen = []
            rng = random.Random(481 + class_id * 13 + j)
            rng.shuffle(candidates)
            while candidates and len(chosen) < count:
                center, sector, angle, samples = candidates.pop(0)
                chosen.append((center, sector))
                candidates.sort(key=lambda c: min(
                    72 if c[0] != h else min(abs(c[1]-k),72-abs(c[1]-k))
                    for h,k in chosen), reverse=True)
                route = f'{name}_{center}_{sector:02}'
                frames = []
                offset = rng.uniform(-.23,.23)
                for index, (x,y) in enumerate(samples):
                    position.setSFVec3f([x,y,.19])
                    rotation.setSFRotation([0,0,1,angle+math.pi+offset])
                    if sim.step(step * stride) == -1:
                        raise RuntimeError('Webots stopped during moving capture')
                    rgb, mask = camera.getImage(), camera.getRecognitionSegmentationImage()
                    if not rgb or not mask:
                        raise RuntimeError(f'Camera data missing on {route}')
                    visible, labels = boxes(np.frombuffer(mask,np.uint8).reshape(height,width,4)[:,:,:3])
                    frame = f'{route}_{index:03}'
                    Image.fromarray(np.frombuffer(rgb,np.uint8).reshape(height,width,4)[:,:,2::-1]).save(
                        OUT / 'images' / split / (frame+'.jpg'), quality=92)
                    (OUT / 'labels' / split / (frame+'.txt')).write_text(labels+'\n' if labels else '')
                    frames.append({'id':frame, 't_s':index*stride*step/1000,
                                   'distance_m':math.dist((x,y),targets[name][center]),
                                   'target_visible':class_id in visible})
                manifest.append({'split':split, 'route':route, 'class':class_id,
                                 'target':name, 'frames':frames})
            if len(chosen) != count:
                raise RuntimeError(f'{split}/{name} has only {len(chosen)} approaches')
            print(f'{split} {name}: {len(chosen)} moving approaches', flush=True)
    (OUT / 'routes.json').write_text(json.dumps(manifest,indent=2)+'\n')


if MOVING:
    capture_routes()
else:
    for j, split in enumerate(('train','val','test')):
        for kind in ('images','labels'):
            (OUT / kind / split).mkdir(parents=True,exist_ok=True)
        count = LIMIT if j == 0 else max(1,LIMIT//5)
        for class_id in range(-1, len(CLASSES)):
            requested = count if class_id >= 0 else max(1, count//2)
            if capture(split, class_id, requested, 914+71*j+class_id) != requested:
                sim.step(step)
                sim.simulationQuit(1)
                raise SystemExit(1)
print('Capture complete', flush=True)
sim.step(step)
sim.simulationQuit(0)
