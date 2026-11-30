"""Deterministic route-level smoke run, without ROS, Webots or learning."""
import json, math
from collections import deque
from pathlib import Path
from .grid import CityGrid
from .engine import Mission
from .plugins import load_policy


def run(profile=None):
    root=Path(__file__).resolve().parent
    profile=Path(profile or root/'profiles/junyong_10_regions')
    cfg=json.loads((profile/'scenario.json').read_text()); grid=CityGrid(profile/'city.pgm')
    truth=CityGrid(profile/'truth.pgm') if cfg.get('prior_excludes_incidents') else grid
    from .perception import RangeObservation
    perception=RangeObservation(grid,truth) if cfg.get('prior_excludes_incidents') else None
    m=Mission(cfg,grid,truth); policy=load_policy(grid,cfg);m.policy_name=policy.policy_name
    for r in m.robots:r['ready']=True
    m.phase='RUNNING';routes={};versions={};concurrent=0
    while m.phase=='RUNNING':
        if perception and int(m.time)%3==0:perception.update(m.robots)
        if int(m.time)%int(cfg['decision_period_s'])==0:
            for i,role,p,j,s in policy.decide(m.observe()):
                if role=='charge_request':m.charge(i)
                elif role=='release_team':m.release_team(j)
                else:m.assign(i,role,p,j,s)
        for r in m.robots:
            i=r['id']
            if versions.get(i)!=(r['version'],perception.revision if perception else 0):
                versions[i]=(r['version'],perception.revision if perception else 0);routes[i]=deque(grid.path(r['xy'],r['target'])[1:]) if r['target'] else deque()
                if r['target'] and not routes[i]:m.failed(i,r['version'])
            budget=cfg['speed_mps'];moved=0.
            while routes[i] and budget>0:
                p=routes[i][0];d=math.dist(r['xy'],p)
                if not truth.visible(r['xy'],p):
                    m.failed(i,r['version']);routes[i].clear();break
                if d<=budget:r['xy']=p;routes[i].popleft();budget-=d;moved+=d
                else:
                    r['xy']=[a+(b-a)*budget/d for a,b in zip(r['xy'],p)];moved+=budget;budget=0
            r['speed']=moved;r['nav_status']='navigating' if routes[i] else 'arrived'
        m.advance(1.)
        if any(r['role']=='survey' for r in m.robots) and any(r['state']=='working' for r in m.robots):concurrent+=1
    result=dict(backend='route-level offline (no dynamics)',phase=m.phase,time_s=m.time,
                surveyed=len(m.surveyed),excluded=len(m.survey_excluded),survey_total=len(cfg['survey']),discovered=len(m.jobs),
                completed=sum(j['state']=='done' for j in m.jobs.values()),concurrent_work_s=concurrent)
    out=root/'results/regions';out.mkdir(parents=True,exist_ok=True)
    (out/'offline_result.json').write_text(json.dumps(result,indent=2))
    (out/'offline_events.json').write_text(json.dumps(m.events,indent=2))
    (out/'offline_final.json').write_text(json.dumps(m.observe(),indent=2))
    print(json.dumps(result))
    return result

if __name__=='__main__':run()
