"""Minimum-crew task scheduling with minimum-cost robot/slot matching."""
import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from .regions import RegionDistancePolicy
from webots_ros2_limo.exploration_bt import Status

class RegionHungarianPolicy(RegionDistancePolicy):
    policy_name='HUNGARIAN | minimum crews + region exploration'
    def teams(self):
        obs=self.obs;remaining=len(set(obs['surveyed'])|set(obs.get('survey_excluded',[])))<len(obs['survey'])
        reserve=self.cfg.get('minimum_explorers',2) if remaining else 0
        pending={k:j for k,j in obs['tasks'].items() if j['state']!='done' and j.get('retry_after_s',0)<=obs['time_s']}
        while pending:
            choices=[]
            for jid,j in pending.items():
                existing=[r for r in obs['robots'] if r['role']=='work' and r['task']==jid]
                missing=max(0,j['minimum']-len(existing))
                if not missing or len(self.pool)-missing<reserve:continue
                slots=[s for s in range(j['maximum']) if s not in {r['slot'] for r in existing}]
                # Zero-cost dummy columns leave surplus slots unused, exactly missing real matches.
                costs=np.full((len(slots),len(self.pool)+len(slots)-missing),1e9)
                costs[:,len(self.pool):]=0
                for a,s in enumerate(slots):
                    p=j['work_positions'][s]
                    for b,r in enumerate(self.pool):
                        if self.blocked(r,p):continue
                        d=self.grid.distance(r['xy'],p);back=self.grid.distance(p,obs['stations'][0]['xy']);speed=self.cfg['speed_mps'];rate=self.cfg['battery_rates']
                        work=j['seconds']-j['progress_s']+(d/speed*self.cfg.get('fire_growth_per_s',0) if j['kind']=='fire' else 0)
                        need=(d+back)/speed*rate['move']+work*rate['work']+self.cfg['reserve']+5
                        if math.isfinite(need) and r['battery']>=need:costs[a,b]=d
                rows,cols=linear_sum_assignment(costs)
                pairs=[(a,b) for a,b in zip(rows,cols) if b<len(self.pool)]
                if len(pairs)!=missing or any(costs[a,b]>=1e9 for a,b in pairs):continue
                crew=[(self.pool[b]['id'],'work',j['work_positions'][slots[a]],jid,slots[a]) for a,b in pairs]
                ds=[costs[a,b] for a,b in pairs];choices.append((max(ds),sum(ds),jid,crew))
            if not choices:break
            _,_,jid,crew=min(choices,key=lambda c:c[:3]);self.proposals.extend(crew)
            ids={p[0] for p in crew};self.busy.update(ids);self.pool=[r for r in self.pool if r['id'] not in ids]
            for i in ids:self.owners.pop(i,None)
            pending.pop(jid)
        return Status.SUCCESS
