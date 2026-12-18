"""Align the LIMO lidar (103 mm forward) to the saved 5 cm occupancy grid."""
from pathlib import Path
import math
import hashlib
import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.optimize import least_squares
import yaml

ROOT = Path(__file__).resolve().parent
MAP = Path.home() / 'maps/stops_1213'
GOAL = yaml.safe_load((ROOT / 'goal.yaml').read_text())
cv2.setNumThreads(1)

def rot(t):
    c,s = math.cos(t), math.sin(t)
    return np.array([[c,s],[-s,c]])

def wrap(t):
    return math.remainder(t, math.tau)

def diff(a,b):
    return np.array([a[0]-b[0],a[1]-b[1],wrap(a[2]-b[2])])

def compose(a,b):
    return np.array([*(a[:2]+b[:2]@rot(a[2])),wrap(a[2]+b[2])])

def offset(pose,odom):
    theta = wrap(pose[2]-odom[2])
    return np.array([*(pose[:2]-odom[:2]@rot(theta)),theta])

def rays(m):
    r=np.asarray(m.ranges)
    a=m.angle_min+np.arange(len(r))*m.angle_increment
    ok=(r>.22)&(r<7)
    return np.stack([r[ok]*np.cos(a[ok])+.103,r[ok]*np.sin(a[ok])],1)

class Matcher:
    def __init__(self,folder=MAP):
        path=folder/'map.pgm'
        meta=yaml.safe_load((folder/'map.yaml').read_text())
        if (hashlib.sha256(path.read_bytes()).hexdigest()!=GOAL['map_sha256']
                or meta['resolution']!=.05 or meta['origin']!=[-3.32,-1.82,0.0]):
            raise ValueError('저장한 지도와 다른 지도입니다.')
        self.image=cv2.imread(str(path),0)[::-1]
        self.origin=np.array(meta['origin'][:2])
        self.dist=distance_transform_edt(self.image!=0)*.05

    def error(self,v,p):
        uv=(p@rot(v[2])+v[:2]-self.origin)/.05-.5
        return map_coordinates(self.dist,uv.T[::-1],order=1,cval=.60)

    def refine(self,p,seed,local=False):
        limit=np.array([.1,.1,.12]) if local else np.array([.17,.17,.16])
        fit=least_squares(self.error,seed,args=(p,),bounds=(seed-limit,seed+limit),
                          max_nfev=14,loss='cauchy',f_scale=.06).x
        error=self.error(fit,p)
        return fit, float(np.mean(error<.11)),float(np.mean(np.exp(-.5*(error/.065)**2)))

    def visibility(self,p,v):
        # Check how often a ray would have passed through a mapped wall.
        laser=np.array([.103,0.])
        length=np.linalg.norm(p-laser,axis=1)
        direction=(p-laser)@rot(v[2])/length[:,None]
        d=np.arange(.10,7.,.04)
        world=v[:2]+laser@rot(v[2])+direction[:,None,:]*d[None,:,None]
        uv=np.floor((world-self.origin)/.05).astype(int)
        h,w=self.image.shape
        hit=self.image[uv[:,:,1].clip(0,h-1),uv[:,:,0].clip(0,w-1)]==0
        first=np.where(hit.any(axis=1),d[hit.argmax(axis=1)],7.)
        return float(np.mean(abs(first-length)<.14)-np.mean(first+.15<length))

    def locate(self,p,from_door=False):
        if len(p)<85:
            raise ValueError('라이다 측정 부족')
        size=144
        grid=np.pad(np.exp(-.5*(self.dist/.08)**2),size).astype('float32')
        candidates=[]
        for deg in range(-180,180,3):
            angle=math.radians(deg)
            uv=np.rint(p@rot(angle)/.05).astype(int)+size
            kernel=np.zeros((2*size+1,2*size+1),'float32')
            np.add.at(kernel,(uv[:,1],uv[:,0]),1)
            score=cv2.matchTemplate(grid,kernel,cv2.TM_CCORR)/len(p)
            score[self.image!=254]=0
            for _ in range(2):
                _,best,_,(u,v)=cv2.minMaxLoc(score)
                seed=self.origin+np.array([u+.5,v+.5])*.05
                candidates.append((best,*seed,angle))
                score[max(0,v-6):v+7,max(0,u-6):u+7]=0
        fitted=[]
        for _,x,y,t in sorted(candidates,reverse=True):
            seed=np.array([x,y,t])
            if any(np.linalg.norm(diff(seed,f))<.16 for f,_,_ in fitted):
                continue
            fitted.append(self.refine(p,seed))
            if len(fitted)>=12:
                break
        if from_door:
            # Explicit physical placement prior, never used to force a poor fit.
            best=max(s for _,_,s in fitted)
            fitted=[(f,u,s+.16*self.visibility(p,f)) for f,u,s in fitted
                    if np.linalg.norm(f[:2]-[.521,-.0324])<.60
                    and abs(wrap(f[2]-.342865))<math.radians(65)
                    and s>=best-.05 and s>.56]
            if not fitted:
                raise ValueError('문 앞 배치와 일치하는 라이다 후보가 없습니다.')
        fitted.sort(key=lambda it:it[2],reverse=True)
        pose,support,score=fitted[0]
        runner=max((s for f,_,s in fitted if np.linalg.norm(diff(f,pose))>.30),default=0)
        if support<.65 or score-runner<.045:
            raise ValueError(f'지도 위치 불확실 (일치율 {support:.0%}, 후보 점수 {score:.2f}/{runner:.2f})')
        return pose,support
