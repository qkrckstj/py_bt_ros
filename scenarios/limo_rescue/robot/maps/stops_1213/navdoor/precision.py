"""Door-frame alignment. xy is base_link relative to the successful grasp."""
from pathlib import Path
from math import radians, hypot, sin, cos, atan2, copysign, isfinite
import numpy as np
from scipy.spatial import cKDTree

XY=.010
YAW=radians(1)
def points(r,a):
    ok=(r>.1)&(r<8)
    return np.stack([r[ok]*np.cos(a[ok])+.103,r[ok]*np.sin(a[ok])],1)

with np.load(Path(__file__).with_name('door_ref.npz')) as ref:
    reference=cKDTree(points(ref['r'],ref['a']))

def match(r,a):
    p=points(r,a)
    if len(p)<130: raise ValueError('insufficient scan')
    # Coarse rotation search avoids local minima after a diagonal approach.
    def score(t):
        u=p@[[cos(t),sin(t)],[-sin(t),cos(t)]]
        return np.minimum(reference.query(u)[0],.08).mean()
    x=y=0.
    t=min(np.linspace(-.30,.30,13),key=score)
    for _ in range(25):
        u=p@[[cos(t),sin(t)],[-sin(t),cos(t)]]
        d,j=reference.query(u+[x,y])
        ok=d<.105
        if ok.mean()<.72:raise ValueError('door not matched')
        w=1/(1+(d[ok]/.035)**2)
        b=reference.data[j[ok]]-u[ok]-[x,y]
        h=np.zeros((len(b),2,3));h[:,0,0]=1;h[:,1,1]=1
        h[:,0,2]=-u[ok,1];h[:,1,2]=u[ok,0]
        dx,dy,dt=np.linalg.lstsq((h*w[:,None,None]).reshape(-1,3),(b*w[:,None]).flatten(),rcond=None)[0]
        x+=dx;y+=dy;t+=dt
    if np.mean(d<.035)<.75 or np.median(d)>.012:raise ValueError('ambiguous scan')
    return float(x),float(y),float(t)

def within(p):
    return hypot(*p[:2])<=XY and abs(p[2])<=YAW

async def align(agent,verify_only=False):
    # A translation with limited steering, then restore the reference heading.
    traveled=0.
    for attempt in range(8):
        batch=await agent.door_samples()
        if len(batch)<3:return False
        x,y,t=np.median(batch,axis=0)
        dist=hypot(x,y)
        agent.report(f'door dx={x:.4f} dy={y:.4f} yaw={np.degrees(t):.2f}')
        if all(map(within,batch)):return True
        if verify_only or attempt==7 or dist>.055 or abs(t)>.30:return False
        if not all(map(isfinite,(x,y,t))):return False
        if dist<=XY:
            if abs(t)<=YAW:continue
            cmd=('spin',-t*.85)
        else:
            # Differential drive cannot strafe. If lateral error dominates,
            # create room with a small straight reverse before re-approaching.
            if abs(x)<.012 and abs(y)>.007:
                if abs(t)>.04:cmd=('spin',-t)
                else:cmd=('line',-.030)
            else:
                heading=max(-.24,min(.24,atan2(-y if x<0 else y,abs(x))))
                e=heading-t
                if abs(e)>.045:cmd=('spin',max(-.24,min(.24,e)))
                else:cmd=('line',copysign(min(.04,dist*.92),-x))
        if cmd[0]=='line':traveled+=abs(cmd[1])
        if traveled>.11 or not await agent.adjust(*cmd):return False
    return False
