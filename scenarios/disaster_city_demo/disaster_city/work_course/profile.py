"""Build the LIMO profile from the uploaded course, preserving ROS map coordinates."""
import json
import math
import os
import random
import re
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy.ndimage import distance_transform_edt, label

from . import PEER_MAP_RADIUS, gate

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


CENTRAL_WALL_START = (-.4922, 3.7439)
CENTRAL_WALL_JOINT = (.055, 2.105)
MERGE_DIVIDER_POINTS = ((-1.50, 5.15), (-.41, 4.72), (-.04, 2.80))
MERGE_DIVIDER_WIDTH = .25
LEFT_INCIDENT_SITE = (-1.75, 3.50)


def wall_segment(start, end):
    dx, dy = end[0]-start[0], end[1]-start[1]
    return (start[0]+dx/2, start[1]+dy/2, dx, dy, math.hypot(dx, dy))


def start_footprint(pose, x, y):
    sx, sy, yaw = pose
    u = (x-sx)*math.cos(yaw)+(y-sy)*math.sin(yaw)
    v = (y-sy)*math.cos(yaw)-(x-sx)*math.sin(yaw)
    return (abs(u) <= .19) & (abs(v) <= .19)


def stage_merge_followers(real_pose, preferred, truth, x, y, resolution):
    """Find the closest usable formation to the virtual course layout."""
    floor = truth > 240
    distance = distance_transform_edt(floor) * resolution
    connected, _ = label(distance > .16)
    from .merge import APPROACH

    near_approach = (x-APPROACH[0])**2 + (y-APPROACH[1])**2
    lane = connected[np.unravel_index(np.argmin(near_approach), x.shape)]
    if not lane:
        raise ValueError('합류 구역의 바닥을 확인할 수 없습니다.')

    sx, sy, _ = real_pose
    gap = gate.SEPARATION + .06
    eligible = ((connected == lane) & (distance >= .24) &
                (y <= gate.WALL_Y-gate.WALL_WIDTH/2-.20) &
                (np.hypot(x-sx, y-sy) >= gap) &
                (near_approach >= (PEER_MAP_RADIUS+.19)**2))
    available = np.column_stack((x[eligible], y[eligible]))
    options = []
    for px, py, yaw in preferred:
        choices = [(px, py, yaw)]
        choices.extend((cx, cy, yaw) for cx, cy in available
                       if math.hypot(cx-px, cy-py) <= .80)
        valid = []
        for pose in choices:
            cx, cy, _ = pose
            near = (x-cx)**2+(y-cy)**2
            index = np.unravel_index(np.argmin(near), x.shape)
            if not eligible[index] or math.hypot(cx-sx,cy-sy) < gap:
                continue
            if not floor[start_footprint(pose, x, y)].all():
                continue
            valid.append((math.hypot(cx-px, cy-py), pose))
        options.append(sorted(valid))

    best = None
    for cost, first in options[0]:
        if len(options) == 1:
            return [first]
        if best is not None and cost >= best[0]:
            break
        for other_cost, second in options[1]:
            if math.dist(first[:2], second[:2]) >= gap:
                score = cost + other_cost
                if best is None or score < best[0]:
                    best = (score, first, second)
                break
    if best is None:
        raise ValueError('실물 위치 주변에서 벽과 리모 사이 여유가 확보되는 가상 리모 출발점을 찾지 못했습니다. '
                         f'실물 좌표 ({sx:.2f}, {sy:.2f})')
    return list(best[1:])


def build(output=OUTPUT, *, real=False, phase2=False, prepared_pose=None, merge=False, third=False):
    if third and not merge:
        raise ValueError('Three LIMOs require the phase 2 merge course')
    if merge and (not phase2 or real):
        raise ValueError("The merge course requires phase2 sim or paired")
    output.mkdir(parents=True, exist_ok=True)
    meta = yaml.safe_load((ASSETS / 'map.yaml').read_text())
    image = Image.open(ASSETS / meta['image']).convert('L')
    # Room side of the curved divider. Close only the prior at the open doorway.
    room = room_mask(image.size)
    prior = np.where(np.asarray(room), np.asarray(image), 205).astype('uint8')
    # Use the same metric footprint for the Webots wall and simulated ray casts.
    main_wall = wall_segment(CENTRAL_WALL_START, CENTRAL_WALL_JOINT)
    cx = main_wall[0]
    segments = [main_wall]
    thickness = .15
    if merge:
        segments = [wall_segment(a, b) for a, b in zip(MERGE_DIVIDER_POINTS, MERGE_DIVIDER_POINTS[1:])]
        thickness = MERGE_DIVIDER_WIDTH
    rows, cols = np.indices(prior.shape)
    resolution = meta['resolution']
    x = meta['origin'][0] + (cols + .5) * resolution
    y = meta['origin'][1] + (image.height - rows - .5) * resolution
    starts = [[.08,.46], [-.60,.70]]
    # The legacy outdoor course seeds its original circular pads.
    if not phase2:
        for sx, sy in starts:
            pad = (x-sx)**2 + (y-sy)**2 <= .32**2
            prior[pad] = np.asarray(image)[pad]
    truth = np.array(image)
    divider = np.zeros(truth.shape, dtype=bool)
    for wx, wy, dx, dy, length in segments:
        wall = ((abs((x-wx)*dx + (y-wy)*dy) <= length**2/2) &
                (abs((y-wy)*dx - (x-wx)*dy) <= thickness*length/2))
        divider |= wall
    if merge:
        joint_x, joint_y = MERGE_DIVIDER_POINTS[1]
        divider |= np.hypot(x-joint_x, y-joint_y) <= thickness/2
    truth[divider] = 0
    # Leave the outdoor wall unknown until LiDAR observes it.
    prior[divider & (np.asarray(image) > 240) if phase2 else divider] = 205 if phase2 else 0
    if merge:
        truth[gate.wall_cells(x, y)] = 0
        pose = prepared_pose if prepared_pose is not None else (*gate.LEAD_START, math.pi)
        followers = [(*gate.SECOND_START, math.pi)]
        if third:
            followers.append((*gate.THIRD_START, math.pi/2))
        footprint = start_footprint(pose, x, y)
        # The live map pose is authoritative, provided the chassis fits.
        if (not footprint.any() or not np.all(truth[footprint] > 240)
                or not x.min()+.19 <= pose[0] <= x.max()-.19
                or not y.min()+.19 <= pose[1] <= y.max()-.19):
            raise ValueError('리모 1의 출발 위치가 지도 밖이거나 벽 또는 미확인 공간과 겹칩니다. '
                             f'측정 좌표 ({pose[0]:.2f}, {pose[1]:.2f})')
        if prepared_pose is not None:
            followers = stage_merge_followers(pose, followers, truth, x, y, resolution)
        placements = [pose, *followers]
        # Seed only the LiDAR blind spots under the chassis.
        for i, placement in enumerate(placements, 1):
            footprint = start_footprint(placement, x, y)
            if not footprint.any() or not np.all(truth[footprint] > 240):
                raise ValueError(f'리모 {i}의 출발 위치가 벽이나 미확인 공간과 겹칩니다.')
            prior[footprint] = 254
    Image.fromarray(truth).save(output / 'course_layout.pgm')
    Image.fromarray(prior).save(output / 'city.pgm')
    meta.update(image='city.pgm', routing_clearance_m=.16, routing_cell_size=.05)
    (output / 'city.yaml').write_text(yaml.safe_dump(meta))
    upper_site = [-.30, 5.15]
    right_site = [.82, 3.90]
    people = [list(LEFT_INCIDENT_SITE), right_site if real else upper_site]
    tasks = [dict(kind='person', xy=p, minimum=1, maximum=1, work_positions=[p],
                  seconds=8, work_zone_radius=.30) for p in people]
    if merge:
        tasks[0] = fire_task(list(LEFT_INCIDENT_SITE), 20)
        # The floor on the west side is too close to the perimeter.
        tasks[0]['work_positions'] = [[LEFT_INCIDENT_SITE[0]+.55, LEFT_INCIDENT_SITE[1]]]
    near_fire = fire_task([.08, 1.50] if real else [-.27, 1.50], 25 if real else 10)
    far_fire_site = [-1.08, 4.05] if merge else [.82, 4.30]
    far_fire = fire_task(upper_site if real else far_fire_site, 10 if real else (50 if merge else 30))
    if merge:
        far_fire['work_positions'] = [[-1.24, 4.57]]
    if not real:
        far_fire['crew_escalation'] = dict(progress_s=random.uniform(42.,45.) if merge else random.uniform(24.,26.),
                                           work_position=[-1.55, 3.78] if merge else [.90, 5.05])
    tasks.extend([near_fire,far_fire])
    if merge:
        tasks.append(fire_task([.82, 4.30], 11))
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
        if prepared_pose is not None:
            door_start = list(prepared_pose[:2])
            door_yaw = prepared_pose[2]
            if not merge:
                follower_start = stage_follower(door_start, room, np.asarray(image), x, y, resolution)
            cfg['phase2_prepared_pose'] = list(prepared_pose)
            if not real:
                cfg['phase2_paired'] = True
        cfg.update(phase2_manual_start=True, starts_outside=False,
                   starts=[door_start, follower_start],
                   start_yaws=[door_yaw,
                               math.atan2(door_start[1]-follower_start[1], door_start[0]-follower_start[0])],
                   charge_xy=list(DOOR_START))
    if merge:
        cfg.update(merge_gate=True, starts=[list(p[:2]) for p in placements],
                   start_yaws=[p[2] for p in placements], charge_xy=list(pose[:2]),
                   initial_battery=[100]*len(placements))
    (output/'scenario.json').write_text(json.dumps(cfg, indent=2))
    world = (COURSE/'worlds/limo_work.wbt').read_text().split('DEF LIMO LimoFourDiff')[0]
    world = world.replace('EXTERNPROTO "../protos/LimoFourDiff.proto"', '')
    if merge:
        world = re.sub(r'^DEF CONE_[12] Solid \{.*?^\}\n', '', world, flags=re.M | re.S)
        # Remove the original painted door line from the merge course.
        world = re.sub(r'^Pose \{ translation -?\d+\.\d+ \.645 \.003 .*'
                       r'geometry Box \{ size \.100 \.040 \.002 \}.*\n',
                       '', world, flags=re.M)
        # Extrude the same occupied-cell runs as the perimeter walls.
        # Existing perimeter cells already have solid geometry.
        for row, occupied in enumerate(divider & (np.asarray(image) >= 200)):
            edges = np.flatnonzero(np.diff(np.r_[False, occupied, False]))
            for left, right in edges.reshape(-1, 2):
                name = f'MERGE_DIVIDER_{row}_{left}'
                world += f"""DEF {name} Solid {{
                  translation {(x[row,left]+x[row,right-1])/2} {y[row,left]} .16
                  children [ Shape {{
                    appearance PBRAppearance {{ baseColor .34 .42 .49 roughness 1 metalness 0 }}
                    geometry DEF {name}_BOX Box {{ size {(right-left)*resolution} {resolution} .32 }}
                  }} ]
                  boundingObject USE {name}_BOX
                }}
"""
    else:
        for i, (wx, wy, dx, dy, length) in enumerate(segments):
            name = 'COURSE_WALL' if i == 0 else 'COURSE_WALL_EXTENSION'
            world += f"""DEF {name} Solid {{
              translation {wx} {wy} .25
              rotation 0 0 1 {math.atan2(dy, dx)}
              children [ Shape {{
                appearance PBRAppearance {{ baseColor .65 .36 .18 roughness 1 }}
                geometry DEF {name}_BOX Box {{ size {length} {thickness} .50 }}
              }} ]
              boundingObject USE {name}_BOX
            }}
"""
    if merge:
        world += f"""DEF MERGE_WALL Solid {{
          translation {(gate.WALL_LEFT+gate.WALL_RIGHT)/2} {gate.WALL_Y} .16
          children [ Shape {{
            appearance PBRAppearance {{ baseColor .34 .42 .49 roughness 1 metalness 0 }}
            geometry DEF MERGE_BOX Box {{ size {gate.WALL_RIGHT-gate.WALL_LEFT} {gate.WALL_WIDTH} .32 }}
          }} ]
          boundingObject USE MERGE_BOX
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
    build(real=os.getenv("CITY_MR") == "1", phase2=os.getenv("COURSE_PHASE2") == "1",
          merge=os.getenv("COURSE_MERGE") == "1", third=os.getenv("COURSE_THIRD") == "1")
