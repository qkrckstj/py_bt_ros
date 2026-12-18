"""Transform a recorded relative centreline into the current odom frame once."""
import json
import math
from pathlib import Path

def route(x,y,yaw):
    recorded=json.loads(Path(__file__).with_name('entry_odom.json').read_text())
    pts=recorded['points']
    if (recorded['frame']!='detour_start' or len(pts)<40 or pts[0]!=[0,0,0]
            or not all(math.isfinite(v) for v in (x,y,yaw))
            or any(len(p)!=3 or not all(math.isfinite(v) for v in p) for p in pts)):
        raise ValueError('우회 기준 궤적 오류')
    length=0.
    for a,b in zip(pts,pts[1:]):
        ds=math.dist(a[:2],b[:2])
        if not .001<ds<.04 or abs(a[2]-b[2])>.25:
            raise ValueError('우회 궤적 불연속')
        length+=ds
    if not 1.64<length<1.71 or not -.53<min(p[1] for p in pts)<-.43:
        raise ValueError('우회 길이 또는 방향 오류')
    c,s=math.cos(yaw),math.sin(yaw)
    return [(x+c*a-s*b,y+s*a+c*b,math.remainder(yaw+h,math.tau)) for a,b,h in pts]
