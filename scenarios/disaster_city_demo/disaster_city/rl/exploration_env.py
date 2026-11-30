"""Lightweight hidden-task training. Range/LOS surrogate, not YOLO inference."""
import copy,math
from collections import deque
import numpy as np
from gymnasium import spaces
from .env import AllocationEnv
from .exploration import ExplorationActions,exploration_encode
from disaster_city.engine import Mission
from disaster_city.grid import CityGrid
from disaster_city.perception import RangeObservation
from disaster_city.allocation import apply_proposals

class ExplorationEnv(AllocationEnv):
    def __init__(self,profile,randomize=True):
        # Parent checks known tasks; build our spaces explicitly for hidden tasks.
        import json
        from pathlib import Path
        self.profile=Path(profile);self.template=json.loads((self.profile/'scenario.json').read_text())
        self.template.update(tasks_known=False,yolo_discovery=False)
        self.randomize=randomize;self.cfg=copy.deepcopy(self.template)
        self.grid=CityGrid(self.profile/'city.pgm');self.truth=CityGrid(self.profile/'truth.pgm')
        self.actions=ExplorationActions(self.grid,self.cfg)
        self.action_space=spaces.Discrete(self.actions.size)
        self.observation_space=spaces.Box(-2.,2.,shape=exploration_encode(Mission(self.cfg,self.grid).observe(),self.actions).shape,dtype=np.float32)
    def reset(self,seed=None,options=None):
        import gymnasium as gym
        gym.Env.reset(self,seed=seed)
        self.cfg=copy.deepcopy(self.template)
        if self.randomize:
            self.cfg['initial_battery']=self.np_random.uniform(50,100,len(self.cfg['starts'])).tolist()
            self.cfg['task_detection_radius']=float(self.np_random.uniform(2.,4.))
            for t in self.cfg['tasks']:t['seconds']*=float(self.np_random.uniform(.8,1.2))
        self.grid=CityGrid(self.profile/'city.pgm')
        self.perception=RangeObservation(self.grid,self.truth,self.cfg.get('perception_radius',3.))
        self.actions=ExplorationActions(self.grid,self.cfg);self.mission=Mission(self.cfg,self.grid,self.truth)
        self.mission.phase='RUNNING'
        for r in self.mission.robots:r['ready']=True
        self.routes={};self.route_versions={};self.invalid=0;self._candidate_key=None;self._candidates={}
        return exploration_encode(self.mission.observe(),self.actions),self.info()
    def move(self,dt):
        changed=self.perception.update(self.mission.robots) if int(self.mission.time)%3==0 else False
        if changed:self.route_versions.clear()
        for r in self.mission.robots:
            i=r['id'];target=r['target']
            if target is None:r['speed']=0.;continue
            if self.route_versions.get(i)!=r['version']:
                self.routes[i]=deque(self.grid.path(r['xy'],target)[1:]);self.route_versions[i]=r['version']
                if not self.routes[i]:self.mission.failed(i,r['version']);continue
            budget=self.cfg['speed_mps']*dt;route=self.routes[i]
            while route and budget>1e-9:
                p=route[0];d=math.dist(r['xy'],p)
                if not self.truth.visible(r['xy'],p):self.mission.failed(i,r['version']);route.clear();break
                if d<=budget:r['xy']=list(p);budget-=d;route.popleft()
                else:r['xy']=[a+(b-a)*budget/d for a,b in zip(r['xy'],p)];budget=0.
            r['speed']=self.cfg['speed_mps'] if route else 0.;r['nav_status']='navigating' if route else 'arrived'
    def step(self,action):
        old=self.mission.time;before=self.potential();options=self.candidates()
        self.invalid+=int(int(action) not in options)
        apply_proposals(self.mission,options.get(int(action),[]));apply_proposals(self.mission,self.actions.safety(self.mission.observe()))
        for _ in range(int(self.cfg['decision_period_s'])):
            self.move(1.);self.mission.advance(1.)
            # Success must cover every hidden incident as in the YOLO runtime.
            if self.mission.phase=='COMPLETE' and len(self.mission.jobs)<len(self.cfg['tasks']):
                self.mission.phase='TIME_LIMIT' if self.mission.time>=self.cfg['horizon_s'] else 'RUNNING'
            if self.mission.phase!='RUNNING':break
        terminal=self.mission.phase!='RUNNING'
        reward=-(self.mission.time-old)/100.+.999*(0 if terminal else self.potential())-before
        if terminal and self.mission.phase!='COMPLETE':reward-=self.cfg['horizon_s']/100.
        return exploration_encode(self.mission.observe(),self.actions),reward,terminal,False,self.info()
    def potential(self):
        return super().potential()+2*len(self.mission.surveyed)/len(self.cfg['survey'])+len(self.mission.jobs)/len(self.cfg['tasks'])
    def info(self):
        d=super().info();d.update(backend='lightweight_range_los_surrogate',surveyed=len(self.mission.surveyed),discovered=len(self.mission.jobs));return d
