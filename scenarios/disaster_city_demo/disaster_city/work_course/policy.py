"""Use the shipped SB3 masked actor to rank public search and service proposals."""
import hashlib
import io
import zipfile
from pathlib import Path

import numpy as np

from disaster_city.allocation import TeamActions
from disaster_city.rl.observation import encode, KINDS


class CoursePPO:
    policy_name = "PPO | cooperative course search and service"

    def __init__(self, grid, cfg):
        self.grid = grid
        self.actions = TeamActions(grid, {**cfg,'starts':[None]*10,'tasks':[None]*7,
                                          'enable_team_release':True})
        path = Path(__file__).resolve().parents[2]/'models/ppo_allocation.zip'
        self.model_path = str(path)
        data = path.read_bytes()
        # Fixed storage order and default Tanh MLP are specific to this checkpoint.
        self.model_sha256 = hashlib.sha256(data).hexdigest()
        if self.model_sha256 != 'b95a6ef0680df2195e64e66ea94666da0a6581c79c6de2f46b944908810bb48e':
            raise ValueError('The course adapter requires the repository allocation checkpoint')
        with zipfile.ZipFile(io.BytesIO(data)) as model:
            with zipfile.ZipFile(io.BytesIO(model.read('policy.pth'))) as state:
                self.layers = []
                for index,n_in,n_out in [(0,271,128),(2,128,128),(8,128,102)]:
                    def tensor(k):
                        return np.frombuffer(state.read(f'archive/data/{k}'),dtype='<f4')
                    self.layers.append((tensor(index).reshape(n_out,n_in),tensor(index+1)))
        self.last_action = 0

    def decide(self, obs, sites, *, fire_only=False):
        jobs, destinations, task_slots = {}, {}, {}
        # Slots 0 and 1 represent detected fire and rescue. The checkpoint
        # has no person or exploration class; both use service features.
        for key,job in obs['tasks'].items():
            if job['state']=='done' or (job['kind']=='fire')!=fire_only:
                continue
            crew = sum(r['role']=='work' and r['task']==key for r in obs['robots'])
            if crew>=job['minimum']:
                continue
            slot = 0 if job['kind']=='fire' else 1
            if str(slot) in jobs:
                continue
            task_slots[key]=str(slot)
            jobs[str(slot)] = {**job,'kind':KINDS[slot]}
            destinations[str(slot)] = ('work',key)
        for slot,p in enumerate(sites,2):
            jobs[str(slot)] = dict(kind=KINDS[slot],xy=p,minimum=1,maximum=1,
                                   work_positions=[p],seconds=1,progress_s=0,assigned=0,
                                   arrived=0,state='pending')
            destinations[str(slot)] = ('survey',None)
        # Fire dispatch can redirect a surveying robot.
        available=('idle','survey') if not sites else ('idle',)
        robots = [{**r,'ready':r['ready'] and r['role'] in available,
                   'task':task_slots.get(r['task'])} for r in obs['robots']]
        state = {**obs,'robots':robots,'tasks':jobs}
        options = self.actions.candidates(state)
        options = {a:v for a,v in options.items() if v and v[0][1]=='work'}
        services={a:v for a,v in options.items() if destinations[v[0][3]][0]=='work'}
        if services:
            options=services
        if not options:
            self.last_action = 0
            return []
        # Retain the original 10 robot / 7 job layout. Padding never participates in recruitment.
        features = encode(state,self.actions)
        n=len(robots)
        jobs_at=1+10*n
        paths_at=jobs_at+11*7
        after_paths=paths_at+7*n
        vector=np.concatenate((features[:jobs_at],np.zeros((10-n)*10),features[jobs_at:after_paths],
                               np.ones((10-n)*7),features[after_paths:])).astype(np.float32)
        for weights,bias in self.layers[:-1]:
            vector=np.tanh(weights@vector+bias)
        weights,bias=self.layers[-1]
        logits=weights@vector+bias
        self.last_action=max(options,key=lambda a:logits[a])
        proposals=[]
        for robot,_,point,slot,position in options[self.last_action]:
            role,task=destinations[slot]
            proposals.append((robot,role,point,task,position if task is not None else None))
        return proposals
