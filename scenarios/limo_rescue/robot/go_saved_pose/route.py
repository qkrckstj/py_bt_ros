"""Test the LIMO's swept footprint on the grid and recent lidar points."""
import math
import numpy as np
from match import GOAL, rot, wrap

TARGET=np.array([GOAL['x'],GOAL['y'],math.radians(GOAL['yaw_deg'])])
ENTRY=np.asarray(GOAL["entry"],float)
VIA=np.asarray(GOAL['via'],float)
SPEED=GOAL['speed_m_s']
# stops_1213/navdoor/nav.yaml local footprint plus its 2 cm padding.
PADDING=.02
HX,HY=.16+PADDING,.11+PADDING

def label(p):
    return f'X={p[0]:.4f} m  Y={p[1]:.4f} m  yaw={math.degrees(p[2]):.2f}°'

def grid_obstacles(m):
    return (np.argwhere(m.image!=254)[:,::-1]+.5)*.05+m.origin

def clearance(pose,points,length=0.,cell=.025):
    if not len(points):return math.inf
    x,y,t=pose
    u,v=((points-[x,y])@rot(-t)).T
    pad=cell*(abs(math.cos(t))+abs(math.sin(t)))
    return float(np.maximum(np.maximum(-u,u-length)-HX,np.abs(v)-HY).min()-pad)

def spin_space(pose,target,points,cell=.025):
    points=points[(abs(points[:,0]-pose[0])<.35)&(abs(points[:,1]-pose[1])<.35)]
    if not len(points):return math.inf
    d=wrap(target-pose[2])
    count=math.ceil(abs(math.degrees(d))/3)+1
    return min(clearance([*pose[:2],t],points,cell=cell)
               for t in np.linspace(pose[2],pose[2]+d,count))

def check_clearance(pose,grid,hits,angle,distance,*,moving):
    """Keep full clearance for planning, before each goal and for live lidar."""
    if angle is not None:
        room=spin_space(pose,angle,grid)
        free=spin_space([0.,0.,0.],wrap(angle-pose[2]),hits,0.)
    else:
        room=clearance(pose,grid,distance)
        free=clearance([0.,0.,0.],hits,min(.32,distance),0.)
    # Do not cancel a drive solely because a map cell touches the extra
    # planning margin. Keep the body check, including unknown map cells.
    moving_forward=moving and angle is None
    map_limit=-PADDING if moving_forward else 0.
    if free<=0 or room<=map_limit:
        cause='라이다' if free<=0 else ('지도 차체 경계' if moving_forward else '지도 여유 공간')
        raise RuntimeError(f'이동 공간 부족 ({cause}, 지도 여유 {room:.3f}m, 라이다 {free:.3f}m, {label(pose)})')

def segment(pose,end):
    x,y=end[:2]-pose[:2]
    return math.atan2(y,x),math.hypot(x,y)

def route(pose,grid):
    if np.linalg.norm(TARGET[:2]-pose[:2])<=.03:
        choices=[[]]
    else:
        choices=[[TARGET[:2]],[VIA,TARGET[:2]]]
        if pose[0]<ENTRY[0]-.08:
            choices.append([ENTRY,VIA,TARGET[:2]])
    for path in choices:
        p=pose.copy()
        ok=True
        for end in path:
            angle,d=segment(p,end)
            if d<.025:continue
            if spin_space(p,angle,grid)<.006 or clearance([*p[:2],angle],grid,d)<.006:
                ok=False
                break
            p=np.array([*end,angle])
        if ok and spin_space(p,TARGET[2],grid)>.006:return path
    raise RuntimeError('지도상 차체 통과 공간 부족. 문 앞 배치와 위치 추정 확인 필요')
