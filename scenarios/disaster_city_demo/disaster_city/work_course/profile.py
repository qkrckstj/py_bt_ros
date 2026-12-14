"""Build the two-LIMO profile from the uploaded course, preserving ROS map coordinates."""
import json
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[4]
COURSE = ROOT / 'simulation/webots_ros2_limo'
ASSETS = COURSE / 'resource/work_course'
OUTPUT = Path(__file__).resolve().parents[1] / 'runtime/work_course'


def build(output=OUTPUT):
    output.mkdir(parents=True, exist_ok=True)
    meta = yaml.safe_load((ASSETS / 'map.yaml').read_text())
    stops = yaml.safe_load((ASSETS / 'stops.yaml').read_text())['stops']
    image = Image.open(ASSETS / meta['image']).convert('L')
    # Room side of the curved divider. Close only the prior at the open doorway.
    room = Image.new('1', image.size)
    ImageDraw.Draw(room).polygon([(108,78),(119,137),(119,142),(79,151),(76,141),
                                 (74,130),(76,120),(88,108),(86,99),(86,91),(96,82)], fill=1)
    prior = np.where(np.asarray(room), np.asarray(image), 205).astype('uint8')
    Image.fromarray(prior).save(output / 'city.pgm')
    meta.update(image='city.pgm', routing_clearance_m=.16, routing_cell_size=.05)
    (output / 'city.yaml').write_text(yaml.safe_dump(meta))
    starts = [stops['candle2'][:2], stops['doll'][:2]]
    targets = [('person', [-1.35, 3.25]), ('fire', [.15, 5.45])]
    tasks = [dict(kind=kind, xy=p, minimum=1, maximum=1, work_positions=[p],
                  seconds=4 if kind=='person' else 6, work_zone_radius=.30)
             for kind,p in targets]
    cfg = dict(starts=starts, start_yaws=[math.pi, math.pi], tasks=tasks, survey=[],
               charge_xy=starts[0], initial_battery=[100,100], speed_mps=.18,
               reserve=0, battery_rates=dict(move=.01, work=.01, idle=0, charge=1),
               horizon_s=1800, fire_growth_per_s=0, require_all_tasks=True,
               discovery_radius=.8, slots=1, course_search=True)
    (output/'scenario.json').write_text(json.dumps(cfg, indent=2))
    world = (COURSE/'worlds/limo_work.wbt').read_text().split('DEF LIMO LimoFourDiff')[0]
    world = world.replace('EXTERNPROTO "../protos/LimoFourDiff.proto"', '')
    for i,(kind,(x,y)) in enumerate(targets):
        shapes = ('Pose { translation 0 0 .23 children [ Shape { appearance PBRAppearance { baseColor .2 .4 .9 } geometry Capsule { radius .07 height .18 } } ] } '
                  'Pose { translation 0 0 .43 children [ Shape { geometry Sphere { radius .075 } } ] }'
                  if kind=='person' else 'Pose { translation 0 0 .16 children [ Shape { appearance PBRAppearance { emissiveColor 1 .25 0 } geometry Cone { bottomRadius .12 height .32 } } ] }')
        world += f'DEF INCIDENT_{i} Transform {{ translation {x} {y} 0 children [ {shapes} ] }}\n'
    (output/'city.wbt').write_text(world)
    return cfg


if __name__ == '__main__':
    build()
