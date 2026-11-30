"""One real Nav2 executor and its 1:1 bounded city replica."""
import json
import math
import os
import sys
import time
from pathlib import Path
from .grid import CityGrid
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'hybrid_real'))
from limits import PhysicalLimits,local_pose,map_pose
from remote_nav import LinkService,RemoteNavigation

class PhysicalRobot:
    def __init__(self,profile):
        self.config=json.loads((profile/'mixed_reality.json').read_text())
        if not self.config.get('physical_motion_enabled',True):raise ValueError('Physical motion disabled pending map alignment')
        if not self.config['physical_start_confirmed']:raise ValueError('Physical placement not confirmed')
        self.anchor=self.config['display_anchor'];self.limits=PhysicalLimits(self.config['physical_bounds'])
        self.grid=CityGrid(profile/('physical_truth.pgm' if (profile/'physical_truth.pgm').exists() else 'truth.pgm'))
        for y in range(self.grid.height):
            for x in range(self.grid.width):
                if not self.limits.pose_safe(self.grid.center((x,y)),self.limits.reserve):self.grid.free.putpixel((x,y),0)
        key=Path(os.environ.get('CITY_REAL_KEY',str(Path(__file__).resolve().parent.parent/'hybrid_real/pairing.key'))).read_bytes()
        self.link=LinkService(os.environ['CITY_REAL_IP'],17444,key)
        self.nav=RemoteNavigation(self.link,self.route);self.version=None;self.reference=None
        self.fault='';self.previous=None;self.speed=0.;self.progress_at=time.monotonic();self.progress_xy=None;self.waypoint=None
    def pose(self):
        s=self.link.status;p=s.get('pose')
        if not self.link.fresh() or not s.get('pose_ready') or not p:return None
        reference=s.get('reference')
        if self.reference is None:self.reference=reference
        if reference!=self.reference:self.fault='REFERENCE_CHANGED';self.stop();return None
        world=map_pose(p,self.anchor)
        if not self.limits.pose_safe(world,self.limits.reserve):self.fault='OUTSIDE_BOUNDARY';self.stop();return None
        now=time.monotonic()
        if self.previous and now-self.previous[0]>.1:
            self.speed=math.dist(world[:2],self.previous[1][:2])/(now-self.previous[0]);self.previous=(now,world)
        elif self.previous is None:self.previous=(now,world)
        return world
    def ready(self):return not self.fault and self.pose() is not None and self.nav.ready() and self.link.status.get('dashboard_route_ready') is not False
    def route(self,goal):
        start=self.pose()
        if start is None or not self.limits.pose_safe(goal,self.limits.reserve):raise ValueError('Invalid physical goal or pose')
        path=self.grid.path(start[:2],goal[:2])
        if not self.limits.path_safe(path):raise ValueError('No path inside physical region')
        return self.reference,local_pose(goal,self.anchor),[local_pose((*p,0.),self.anchor)[:2] for p in path]
    def stop(self):self.nav.cancel();self.link.tick({'kind':'stop'})
    def execute(self,engine):
        r=engine.robots[0]
        if not self.ready():self.stop();r['nav_status']='physical_not_ready';return
        if r['target'] is None or (r['role']=='work' and engine.in_work_area(r)):
            self.stop();r['nav_status']='work_area' if r['target'] else 'idle';return
        state=self.nav.poll()
        if state=='SUCCEEDED' and self.version==r['version']:
            self.version=None
        if self.version!=r['version']:
            if self.nav.poll() in ('SENDING','NAVIGATING','CANCELING'):
                self.stop();return
            self.version=r['version'];p=self.pose();target=r['target'];yaw=math.atan2(target[1]-p[1],target[0]-p[0])
            path=self.grid.path(p[:2],target)
            if not path:self.stop();engine.failed(0,r['version']);return
            waypoint=path[-1]
            travelled=0.
            for a,b in zip(path,path[1:]):
                travelled+=math.dist(a,b)
                if travelled>=.8:waypoint=b;break
            self.waypoint=waypoint
            yaw=math.atan2(waypoint[1]-p[1],waypoint[0]-p[0])
            self.nav.start([*waypoint,yaw]);self.progress_at=time.monotonic();self.progress_xy=p[:2]
        state=self.nav.poll();r['nav_status']=state.lower()
        if state in ('FAILED','CANCELED','REJECTED','ABORTED'):
            self.stop();engine.failed(0,r['version']);return
        if state=='SUCCEEDED':self.link.tick({'kind':'stop'});return
        p=self.pose()
        if p and math.dist(p[:2],self.progress_xy)>.08:self.progress_at=time.monotonic();self.progress_xy=p[:2]
        if time.monotonic()-self.progress_at>40:
            self.stop();engine.failed(0,r['version']);return
        # City scenario has no lunar shadow constraints. Physical guards remain active.
        self.link.tick({**self.nav.payload,'shadow_permit':True})
    def close(self):self.stop();self.link.shutdown()
