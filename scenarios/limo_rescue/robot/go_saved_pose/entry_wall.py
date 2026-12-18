"""Odometry-triggered wall localization. This module never publishes velocity or TF."""
from collections import deque
from math import cos, sin, radians, hypot, remainder, tau, isfinite
from pathlib import Path
import json
import yaml


def compose(a, b):
    x,y,h=a
    c,s=cos(h),sin(h)
    return x+c*b[0]-s*b[1], y+s*b[0]+c*b[1], remainder(h+b[2],tau)


def inverse(a):
    x,y,h=a
    return -x*cos(h)-y*sin(h), x*sin(h)-y*cos(h), -h


def near(a,b,meters,angle):
    return (hypot(a[0]-b[0],a[1]-b[1]) <= meters and
            abs(remainder(a[2]-b[2],tau)) <= radians(angle))


def reference():
    root=Path(__file__).resolve().parent
    goal=yaml.safe_load((root/'entry.yaml').read_text())
    end=json.loads((root.parent/'nav2_turn_reverse/entry_odom.json').read_text())['points'][-1]
    target=(goal['x'],goal['y'],radians(goal['yaw_deg']))
    if goal['frame_id']!='map' or len(end)!=3 or not all(map(isfinite,(*target,*end))):
        raise ValueError('입구 기준 오류')
    return target,end


class Entry:
    def __init__(self,start,token,owner):
        self.token,self.owner=token,owner
        self.start=start
        self.target,end=reference()
        self.finish=compose(start,end)
        # Search prior only. Never publish this transform as an observation.
        self.seed=compose(self.target,inverse(self.finish))
        self.turn=None
        self.active=False
        self.locked=False
        self.samples=deque(maxlen=5)
        self.forward=0.

    def advance(self,odom):
        if self.active:
            return False
        h=remainder(odom[2]-self.start[2],tau)
        if self.turn is None:
            if -radians(105)<=h<=-radians(75):
                self.turn=odom
            return False
        x,y,_=compose(inverse(self.turn),odom)
        self.forward=x
        if x>=.15 and abs(y)<.10 and -radians(115)<=h<=-radians(45):
            self.active=True
            return True
        return False

    def observe(self,stamp,odom,pose):
        if not self.active or not near(pose,compose(self.seed,odom),.22,12):
            self.samples.clear()
            return False
        transform=compose(pose,inverse(odom))
        if self.samples and not 0<stamp-self.samples[-1][0]<.28:
            self.samples.clear()
        self.samples.append((stamp,transform))
        # Compare estimates at a common robot pose, independent of odom origin.
        if len(self.samples)<5 or stamp-self.samples[0][0]<.30:
            return False
        if not all(near(compose(t,odom),pose,.035,3) for _,t in self.samples):
            return False
        self.locked=True
        return True
