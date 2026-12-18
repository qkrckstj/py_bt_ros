"""Lidar approach, relative to the saved door grasp scan."""
from math import atan2,hypot,cos,sin
import numpy as np
from precision import points,reference,within,match

def locate(r,a,prior=None):
    p=points(r,a)
    if len(p)<130: raise ValueError('insufficient scan')
    if prior is None:
        grid=np.array(np.meshgrid(np.arange(-.35,-.14,.035),np.arange(-.105,.106,.035))).reshape(2,-1).T
        def candidate(t):
            u=p[::4]@[[cos(t),sin(t)],[-sin(t),cos(t)]]
            costs=np.minimum(reference.query(u[None]+grid[:,None])[0],.085).mean(1)
            return costs.min(),*grid[costs.argmin()],t
        _,x,y,t=min(candidate(t) for t in np.arange(-.32,.321,.04))
        grid=np.array([x,y])+np.array(np.meshgrid(np.arange(-.03,.031,.01),np.arange(-.03,.031,.01))).reshape(2,-1).T
        _,x,y,t=min(candidate(v) for v in t+np.arange(-.04,.041,.01))
    else:x,y,t=prior
    for _ in range(36):
        u=p@[[cos(t),sin(t)],[-sin(t),cos(t)]]
        d,j=reference.query(u+[x,y])
        ok=d<.09
        if ok.mean()<.65:raise ValueError('poor overlap')
        w=1/(1+(d[ok]/.035)**2)
        b=reference.data[j[ok]]-u[ok]-[x,y]
        h=np.zeros((len(b),2,3));h[:,0,0]=1;h[:,1,1]=1
        h[:,0,2]=-u[ok,1];h[:,1,2]=u[ok,0]
        dx,dy,dt=np.linalg.lstsq((h*w[:,None,None]).reshape(-1,3),(b*w[:,None]).flatten(),rcond=None)[0]
        x+=dx;y+=dy;t+=dt
        if max(abs(dx),abs(dy),abs(dt))<.0001:break
    if (d<.045).mean()<.70 or np.median(d)>.022:raise ValueError(('uncertain match',np.median(d),(d<.045).mean()))
    return np.array([x,y,t])

def action(p):
    x,y,t=p
    if not np.isfinite(p).all() or not -.36<=x<=.010 or abs(y)>.10 or abs(t)>.40:
        raise ValueError('outside approach corridor')
    if hypot(x,y)<=.010:
        return ('spin',-t*.9) if abs(t)>.017 else ('wait',0.)
    if x>=0 or abs(y)>.009-.36*x:raise ValueError('lateral offset too large')
    heading=np.clip(atan2(-y,-x),-.30,.30)
    if abs(y)<.005:heading=0.
    err=heading-t
    if abs(err)>.038:return 'spin',float(np.clip(err,-.23,.23))
    return 'line',min(.065,-x*.93)

def predict(p,k,v):
    x,y,t=p
    return np.array([x+v*cos(t),y+v*sin(t),t]) if k=='line' else np.array([x,y,t+v])

async def approach(agent):
    prior=None
    travel=0.
    for step in range(18):
        batch=await agent.measure(prior)
        if len(batch)!=3:raise ValueError('unstable or stale scans')
        p=np.median(batch,axis=0)
        print('door frame x,y,yaw_deg',*np.round([*p[:2],np.degrees(p[2])],4),flush=True)
        if prior is None:
            if not -.36<=p[0]<=-.14:raise ValueError('unexpected staging distance')
        elif np.any(abs(p-prior)>[.035,.035,.10]):raise ValueError('motion mismatch')
        if all(map(within,batch)):
            final=await agent.door_samples()
            return len(final)==3 and all(map(within,final))
        k,v=action(p)
        if k=='line':travel+=v
        if travel>.39 or step==17:return False
        prior=predict(p,k,v)
        if k=='wait':continue
        await agent.pause(.15)
        print('Nav2',k,round(v,4),flush=True)
        if not await agent.adjust(k,v):return False
    return False
