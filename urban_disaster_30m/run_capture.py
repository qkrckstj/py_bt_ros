"""Launch a temporary Webots world with recognition IDs for the six classes."""
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent
CLASSES = {
    'fire': r'FIRE_INCIDENT',
    'electrical_box': r'DAMAGED_UTILITY_CABINET',
    'hydrant': r'BROKEN_HYDRANT_MODEL',
    'small_rubble': r'SMALL_DEBRIS_[0-6]',
    'large_rubble': r'LARGE_DEBRIS_[0-5]|DISPLACED_CONCRETE_BARRIER_[AB]',
    'sinkhole': r'SINKHOLE_WALL|SINKHOLE_BOTTOM',
}
COLORS = [(231,53,27),(29,217,51),(37,73,233),(229,203,43),(191,39,211),(43,203,211)]
RUBBLE_TREE = os.environ.get("DISASTER_CLASSES") == "rubble_tree"
if RUBBLE_TREE:
    CLASSES["fallen_tree"] = r"FALLEN_TREE_TRUNK|TREE_LIMB_\d+|FALLEN_TREE_CROWN_\d+_\d+"
    COLORS.append((101, 177, 73))
LARGE_ONLY = os.environ.get('DISASTER_CLASSES') == 'large_rubble'
RUBBLE_ONLY = os.environ.get('DISASTER_CLASSES') == 'rubble'
MOVING = RUBBLE_ONLY and os.environ.get('DISASTER_CAPTURE_MODE') == 'moving'
OUTPUT = ROOT / 'training' / 'rubble' if RUBBLE_ONLY else ROOT / 'training'
if RUBBLE_TREE:
    OUTPUT /= "rubble_tree"
if LARGE_ONLY:
    OUTPUT /= 'large_column'
if MOVING:
    OUTPUT /= 'moving'
if LARGE_ONLY or RUBBLE_ONLY or RUBBLE_TREE:
    required = {'large_rubble'} if LARGE_ONLY else {'small_rubble', 'large_rubble'}
    if RUBBLE_TREE:
        required.add("fallen_tree")
    palette = dict(zip(CLASSES, COLORS, strict=True))
    CLASSES = {name: pattern for name, pattern in CLASSES.items() if name in required}
    COLORS = [palette[name] for name in CLASSES]



if __name__ == '__main__':
    world = (ROOT / 'worlds/urban_disaster.wbt').read_text()
    for (_, pattern), color in zip(CLASSES.items(), COLORS):
        rgb = ' '.join(f'{channel / 255:.8f}' for channel in color)
        world, count = re.subn(rf'^DEF ({pattern}) (?:Group|Solid|Pose) \{{',
                               rf'DEF \1 Solid {{ recognitionColors [ {rgb} ]',
                               world, flags=re.M)
        assert count
    world += '''
Robot {
  supervisor TRUE
  controller "disaster_capture"
  children [ Camera {
    name "dataset_camera"
    width 480
    height 360
    fieldOfView 1.25
    recognition Recognition { segmentation TRUE occlusion 2 maxRange 25 maxObjects -1 }
  } ]
}
'''
    with tempfile.NamedTemporaryFile(dir=ROOT / 'worlds', suffix='.wbt', prefix='capture_') as handle:
        handle.write(world.encode())
        handle.flush()
        path = Path(handle.name)
        try:
            subprocess.run(['webots', '--batch', '--no-rendering', '--mode=fast',
                            '--stdout', '--stderr', str(path)], check=True,
                           env={**os.environ, 'PYTHONDONTWRITEBYTECODE': '1'})
        finally:
            path.with_name('.' + path.stem + '.wbproj').unlink(missing_ok=True)
