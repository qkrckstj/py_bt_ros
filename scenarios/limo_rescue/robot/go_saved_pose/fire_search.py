"""Single-frame front YOLO selection using capture-time localization. Coordinates from 탐색위치.yaml."""
import math
import time
import json
from collections import deque

ANCHORS = {1:(2.3255,.7342), 2:(2.2757,1.099), 3:(2.1369,1.4826)}


def row_id(detections, target, pose):
    """Use a full row only when its relative bearings agree with the map."""
    x,y,h=pose
    def center(d):
        l,t,w,b=d['xywh']
        return l+w/2,t+b/2
    row=[d for d in detections if d['label'] in ('candle_lit','candle_unlit')
         and d['score']>=.25 and abs(center(d)[1]-center(target)[1])<=40]
    if len(row)!=3 or sum(d['label']=='candle_lit' for d in row)!=1:
        return 0
    row.sort(key=lambda d:center(d)[0])
    us=[center(d)[0] for d in row]
    if any(b-a<40 for a,b in zip(us,us[1:])) or not 8<us[0]<us[2]<632:
        return 0
    px,py=x+.105*math.cos(h),y+.105*math.sin(h)
    bearings=sorted(((math.degrees(math.remainder(math.atan2(b-py,a-px)-h,math.tau)),i)
                     for i,(a,b) in ANCHORS.items()),reverse=True)
    residuals=[angle-math.degrees(math.atan2(320-u,530)) for (angle,_),u in zip(bearings,us)]
    if max(map(abs,residuals))>9 or max(residuals)-min(residuals)>5:
        return 0
    return bearings[row.index(target)][1]


def classify(detections, pose):
    x,y,h = pose
    lit = [d for d in detections if d['label']=='candle_lit' and .45<=d['score']<=1]
    if len(lit)!=1:
        return -1 if lit else None
    left,top,w,height = lit[0]['xywh']
    u = left+w/2
    if not (2<left<left+w<638 and 0<height and 0<=top<480):
        return 0
    full=row_id(detections,lit[0],pose)
    if full:
        return full
    # Require the same nearest surveyed candle across plausible 640px intrinsics
    # and camera offsets. Do not guess from the ordering of a partial view.
    ids=set()
    for focal in (440,620):
        for offset in (.05,.16):
            px,py=x+offset*math.cos(h),y+offset*math.sin(h)
            ray=h+math.atan2(320-u,focal)
            ranks=sorted((abs(math.degrees(math.remainder(math.atan2(b-py,a-px)-ray,math.tau))),i)
                         for i,(a,b) in ANCHORS.items())
            if ranks[0][0]>6 or ranks[1][0]-ranks[0][0]<3:
                return 0
            ids.add(ranks[0][1])
    return ids.pop() if len(ids)==1 else 0

class Watch:
    def __init__(self,run):
        self.run=run
        self.frames=deque(maxlen=24)
    def receive(self,msg):
        try:
            d=json.loads(msg.data)['front']
            stamp=float(d['frame_s'])
            if (d['run']==self.run and d['available'] and 0<=time.monotonic()-stamp<1.6
                    and (not self.frames or stamp>self.frames[-1][0])):
                self.frames.append((stamp,d['detections']))
        except (TypeError,KeyError,ValueError):
            return
    def fresh(self):
        if not self.frames or time.monotonic()-self.frames[-1][0]>1.6:
            raise RuntimeError('전방 YOLO 영상 지연 또는 연결 끊김')
    def target(self,since,pose_at):
        self.fresh()
        stamp,ds=self.frames[-1]
        if stamp<since or stamp<=getattr(self,'checked',-1):
            return None
        if not any(d['label']=='candle_lit' and .45<=d['score']<=1 for d in ds):
            self.checked=stamp
            return None
        pose=pose_at(stamp)
        if pose is None:
            return None
        self.checked=stamp
        number=classify(ds,pose)
        if number==-1:
            raise RuntimeError('켜진 초 여러 개 감지. 작업 위치 선택 중단')
        if number==3:
            raise RuntimeError('초 3번 작업 위치 미등록. 정지')
        if number==0:
            print('불 감지, 초 번호 불명확. 탐사 경로 유지',flush=True)
            return None
        return number


def select_on_route(watch,pose_at,travel,waypoints,since):
    """Return immediately on identification, even with a navigation goal active."""
    for wp in waypoints:
        number=watch.target(since,pose_at)
        if number is None:
            number=travel(wp,since)
        if number is not None:
            return number
    number=watch.target(since,pose_at)
    if number is None:
        raise RuntimeError('탐사 경로 종료. 작업 가능한 불 위치를 찾지 못했습니다.')
    return number
