"""Build the two-LIMO profile from the uploaded course, preserving ROS map coordinates."""
import json
import math
import os
import random
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy.ndimage import distance_transform_edt

from . import PEER_MAP_RADIUS

ROOT = Path(__file__).resolve().parents[4]
COURSE = ROOT / 'simulation/webots_ros2_limo'
ASSETS = COURSE / 'resource/work_course'
OUTPUT = Path(__file__).resolve().parents[1] / 'runtime/work_course'
DOOR_START = (.78, .075)
FOLLOWER_START = (1.45, .54)
DOOR_YAW = math.atan2(.05 - DOOR_START[1], .39 - DOOR_START[0])


def fire_task(xy, seconds):
    x, y = xy
    return dict(kind='fire', xy=xy, minimum=1, maximum=1,
                work_positions=[[x-.55, y]], require_assigned_slot=True,
                seconds=seconds, work_zone_radius=.18)


def room_mask(size):
    room = Image.new('1', size)
    ImageDraw.Draw(room).polygon([(108,78),(119,137),(119,142),(79,151),(76,141),
                                 (74,130),(76,120),(88,108),(86,99),(86,91),(96,82)], fill=1)
    return np.asarray(room)


def stage_follower(real_xy, room, image, x, y, resolution):
    # Keep the waiting robot's navigation keep-out clear of the actual start.
    separation = PEER_MAP_RADIUS + .22
    if math.dist(real_xy, FOLLOWER_START) >= separation:
        return list(FOLLOWER_START)
    clearance = distance_transform_edt(image > 240) * resolution
    cells = room & (clearance >= .24)
    cells &= np.hypot(x - real_xy[0], y - real_xy[1]) >= separation
    cells &= np.hypot(x - DOOR_START[0], y - DOOR_START[1]) >= separation
    if not cells.any():
        raise ValueError('실물 출발 자세와 분리된 가상 리모 대기 위치를 찾지 못했습니다.')
    candidates = np.column_stack((x[cells], y[cells]))
    return candidates[np.argmin(np.linalg.norm(candidates - FOLLOWER_START, axis=1))].tolist()


def build(output=OUTPUT, *, real=False, phase2=False, prepared_pose=None):
    output.mkdir(parents=True, exist_ok=True)
    meta = yaml.safe_load((ASSETS / 'map.yaml').read_text())
    image = Image.open(ASSETS / meta['image']).convert('L')
    # Room side of the curved divider. Close only the prior at the open doorway.
    room = room_mask(image.size)
    prior = np.where(np.asarray(room), np.asarray(image), 205).astype('uint8')
    # Use the same metric footprint for the physical scene and navigation maps.
    # CONE_1 and CONE_2 centers in limo_work.wbt (ROS map frame).
    ax, ay = -.4922, 3.7439
    bx, by = .0550, 2.1050
    dx, dy = bx-ax, by-ay
    length = math.hypot(dx, dy)
    cx, cy = (ax+bx)/2, (ay+by)/2
    thickness = .15
    rows, cols = np.indices(prior.shape)
    resolution = meta['resolution']
    x = meta['origin'][0] + (cols + .5) * resolution
    y = meta['origin'][1] + (image.height - rows - .5) * resolution
    starts = [[.08,.46], [-.60,.70]]
    # The forward-facing scans cannot observe the floor under the chassis.
    # Seed the surveyed departure pads, preserving obstacles from the map.
    for sx, sy in starts:
        pad = (x-sx)**2 + (y-sy)**2 <= .32**2
        prior[pad] = np.asarray(image)[pad]
    wall = ((abs((x-cx)*dx + (y-cy)*dy) <= length**2/2) &
            (abs((y-cy)*dx - (x-cx)*dy) <= thickness*length/2))
    truth = np.array(image)
    truth[wall] = prior[wall] = 0
    Image.fromarray(truth).save(output / 'course_layout.pgm')
    Image.fromarray(prior).save(output / 'city.pgm')
    meta.update(image='city.pgm', routing_clearance_m=.16, routing_cell_size=.05)
    (output / 'city.yaml').write_text(yaml.safe_dump(meta))
    upper_site = [-.30, 5.15]
    right_site = [.82, 3.90]
    people = [[-1.75, 3.50], right_site if real else upper_site]
    tasks = [dict(kind='person', xy=p, minimum=1, maximum=1, work_positions=[p],
                  seconds=8, work_zone_radius=.30) for p in people]
    near_fire = fire_task([.08, 1.50] if real else [-.27, 1.50], 25 if real else 10)
    far_fire = fire_task(upper_site if real else [.82, 4.30], 10 if real else 30)
    if not real:
        far_fire['crew_escalation'] = dict(progress_s=random.uniform(24.,26.),
                                           work_position=[.90,5.05])
    tasks.extend([near_fire,far_fire])
    cfg = dict(starts=starts, starts_outside=True, start_yaws=[math.pi/2, math.pi/2], tasks=tasks, survey=[],
               charge_xy=starts[0], initial_battery=[100,100], speed_mps=.18,
               reserve=0, battery_rates=dict(move=.01, work=.01, idle=0, charge=1),
               horizon_s=1800, fire_growth_per_s=0, require_all_tasks=True,
               discovery_radius=.8, slots=1, course_search=True,
               simulated_scan_fire_detection=not real, survey_split_x=cx)
    if phase2:
        door_start = list(DOOR_START)
        follower_start = list(FOLLOWER_START)
        door_yaw = DOOR_YAW
        if real and prepared_pose is not None:
            door_start = list(prepared_pose[:2])
            door_yaw = prepared_pose[2]
            follower_start = stage_follower(door_start, room, np.asarray(image), x, y, resolution)
            cfg['phase2_prepared_pose'] = list(prepared_pose)
        cfg.update(phase2_manual_start=True, starts_outside=False,
                   starts=[door_start, follower_start],
                   start_yaws=[door_yaw,
                               math.atan2(door_start[1]-follower_start[1], door_start[0]-follower_start[0])],
                   charge_xy=list(DOOR_START))
    (output/'scenario.json').write_text(json.dumps(cfg, indent=2))
    world = (COURSE/'worlds/limo_work.wbt').read_text().split('DEF LIMO LimoFourDiff')[0]
    world = world.replace('EXTERNPROTO "../protos/LimoFourDiff.proto"', '')
    world += f"""DEF COURSE_WALL Solid {{
      translation {cx} {cy} .25
      rotation 0 0 1 {math.atan2(dy, dx)}
      children [ Shape {{
        appearance PBRAppearance {{ baseColor .65 .36 .18 roughness 1 }}
        geometry DEF COURSE_WALL_BOX Box {{ size {length} {thickness} .50 }}
      }} ]
      boundingObject USE COURSE_WALL_BOX
    }}
"""
    for i,task in enumerate(tasks):
        x,y=task['xy']
        shapes = ('Pose { translation 0 0 .23 children [ Shape { appearance PBRAppearance { baseColor .2 .4 .9 } geometry Capsule { radius .07 height .18 } } ] } '
                  'Pose { translation 0 0 .43 children [ Shape { geometry Sphere { radius .075 } } ] }')
        if task['kind']=='fire':
            shapes = (f'DEF FLAME_POSE_{i} Pose {{ translation 0 0 .16 children [ Shape {{ '
                      f'appearance PBRAppearance {{ emissiveColor 1 .25 0 }} '
                      f'geometry DEF FLAME_{i} Cone {{ bottomRadius .12 height .32 }} }} ] }}')
        world += f'DEF INCIDENT_{i} Transform {{ translation {x} {y} 0 children [ {shapes} ] }}\n'
    (output/'city.wbt').write_text(world)
    return cfg


if __name__ == '__main__':
    build(real=os.getenv("CITY_MR") == "1", phase2=os.getenv("COURSE_PHASE2") == "1")
