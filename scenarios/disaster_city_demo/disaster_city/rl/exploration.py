"""Hidden-task allocation: shared public-state actions for training and Webots."""
import math
import numpy as np
from disaster_city.allocation import TeamActions
from disaster_city.rl.env import encode

class ExplorationActions(TeamActions):
    def __init__(self,grid,cfg):
        super().__init__(grid,cfg)
        self.survey_offset=self.size
        self.size+=len(cfg['survey'])
    def candidates(self,obs):
        options=super().candidates(obs)
        visited=set(obs['surveyed'])|set(obs.get('survey_excluded',[]))
        reserved={tuple(r['target']) for r in obs['robots'] if r['role']=='survey' and r['target']}
        for site,p in enumerate(obs['survey']):
            if site in visited or tuple(p) in reserved:continue
            pool=[]
            for r in obs['robots']:
                if r['role']!='idle' or not r['ready'] or r['cooldown']>obs['time_s']:continue
                if any(b['until']>obs['time_s'] and math.dist(p,b['xy'])<.4 for b in r.get('blocked_targets',[])):continue
                d=self.grid.distance(r['xy'],p)
                back=self.grid.distance(p,obs['stations'][0]['xy'])
                need=(d+back)/self.cfg['speed_mps']*self.cfg['battery_rates']['move']+self.cfg['reserve']+5
                if math.isfinite(need) and r['battery']>=need:pool.append((d,r['id']))
            if pool:
                _,i=min(pool);options[self.survey_offset+site]=[(i,'survey',p,None,None)]
        return options

def exploration_encode(obs,actions):
    base=encode(obs,actions).tolist();visited=set(obs['surveyed'])|set(obs.get('survey_excluded',[]))
    for i,p in enumerate(obs['survey']):
        reserved=any(r['role']=='survey' and r['target']==p for r in obs['robots'])
        distance=min((actions.grid.distance(r['xy'],p) for r in obs['robots'] if r['role']=='idle'),default=math.inf)
        base.extend([p[0]/20,p[1]/20,float(i in visited),float(reserved),min(1,distance/actions.cfg['speed_mps']/actions.cfg['horizon_s'])])
    return np.asarray(base,dtype=np.float32)

class ExplorationPpo:
    policy_name='PPO | hidden tasks + survey allocation'
    def __init__(self,grid,cfg,path):
        import torch
        from sb3_contrib import MaskablePPO
        torch.set_num_threads(2)
        self.actions=ExplorationActions(grid,cfg);self.model=MaskablePPO.load(path,device='cpu')
        import hashlib
        from pathlib import Path
        self.model_path=str(Path(path).resolve())
        self.model_sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest()
        if self.model.action_space.n!=self.actions.size:raise ValueError('Exploration PPO action mismatch')
        self.last_action=None
    def decide(self,obs):
        options=self.actions.candidates(obs);mask=np.zeros(self.actions.size,dtype=bool);mask[list(options)]=True
        a,_=self.model.predict(exploration_encode(obs,self.actions),deterministic=True,action_masks=mask)
        self.last_action=int(a)
        return options[int(a)]+self.actions.safety(obs)
