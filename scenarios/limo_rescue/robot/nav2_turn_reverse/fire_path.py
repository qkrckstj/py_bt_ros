"""Map path for the LIMO immediately after the door pull. No drive commands."""
import math
from pathlib import Path

import yaml


def load_target(filename):
    data = yaml.safe_load(Path(filename).expanduser().read_text())
    if data['frame_id'] != 'map':
        raise ValueError('탐색 좌표는 map 기준이어야 합니다.')
    for key in ('entry', 'via'):
        if len(data[key]) != 2:
            raise ValueError(key)
    if not all(math.isfinite(x) for x in (*data['entry'], *data['via'],
                                           data['x'], data['y'], data['yaw_deg'])):
        raise ValueError('Invalid fire goal')
    return data


def interpolate(a, b, t):
    return tuple(x + (y-x)*t for x, y in zip(a, b))


def round_corners(points, spacing=0.02):
    """Quadratic tangent joins; never require stopping at a control point."""
    result = [points[0]]

    def line(end):
        start = result[-1]
        n = math.ceil(math.dist(start, end)/spacing)
        result.extend(interpolate(start, end, i/n) for i in range(1, n+1))

    for a, b, c in zip(points, points[1:], points[2:]):
        before, after = math.dist(a,b), math.dist(b,c)
        reach = min(before, after)/2
        if not reach:
            continue
        start = interpolate(b, a, reach/before)
        end = interpolate(b, c, reach/after)
        line(start)
        n = math.ceil(2*reach/spacing)
        for i in range(1, n+1):
            t = i/n
            result.append(interpolate(interpolate(start,b,t), interpolate(b,end,t),t))
    line(points[-1])
    return result


def route(start, leg, target):
    # First wrap around the open door on the right, then follow the saved
    # passage centreline.
    x, y = start['x'], start['y']
    yaw = math.radians(start['yaw_deg'])
    # Begin turning while rolling so that the back corner moves away
    # from the wall instead of sweeping it during an in-place pivot.
    lead = (x + leg/4*math.cos(yaw), y + leg/4*math.sin(yaw))
    outer = (lead[0] + leg*math.sin(yaw), lead[1] - leg*math.cos(yaw))
    entry, via = target['entry'], target['via']
    # The lower wall changes heading before the narrow entrance. Use a
    # separate approach tangent along the original start heading (12.972°).
    bend = (entry[0]-leg, entry[1]-leg*math.tan(math.radians(12.972)))
    points = round_corners([(x,y), lead, outer, bend, entry, via, (target['x'],target['y'])])
    poses = [(x,y,math.atan2(by-y,bx-x)) for (x,y),(bx,by) in zip(points,points[1:])]
    poses.append((target['x'], target['y'], math.radians(target['yaw_deg'])))
    return poses


def message(poses,frame='map'):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path as RosPath
    path = RosPath()
    # Zero stamps request the latest map transform throughout the action.
    path.header.frame_id = frame
    for x,y,yaw in poses:
        p = PoseStamped()
        p.header.frame_id = frame
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        path.poses.append(p)
    return path
