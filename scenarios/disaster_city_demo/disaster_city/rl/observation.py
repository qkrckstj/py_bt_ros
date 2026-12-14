"""Public inputs shared by PPO training and deployment."""
import numpy as np

ROLES=('idle','survey','work','queue','charge')
KINDS=('fire','power_box','hydrant','small_debris','large_debris','fallen_tree','cordon')


def encode(obs, actions):
    """Only the same public state available to the runtime allocator."""
    cfg=actions.cfg;grid=actions.grid;speed=cfg['speed_mps'];h=cfg['horizon_s'];v=[obs['time_s']/h]
    robots=obs['robots'];charger=obs['stations'][0]['xy']
    def duration(a,b):return min(1.,grid.distance(a,b)/speed/h)
    for r in robots:
        target=r['target'] or r['xy']
        v.extend([r['xy'][0]/20,r['xy'][1]/20,r['battery']/100,ROLES.index(r['role'])/4,
                  target[0]/20,target[1]/20,duration(r['xy'],target),duration(r['xy'],charger),
                  float(r['state']=='working'),max(0.,r['cooldown']-obs['time_s'])/h])
    for i in range(actions.max_tasks):
        t=obs['tasks'].get(str(i))
        if t is None:v.extend([0.]*11);continue
        v.extend([1.,t['xy'][0]/20,t['xy'][1]/20,KINDS.index(t['kind'])/6,
                  t['minimum']/10,t['maximum']/10,t['progress_s']/max(1,t['seconds']),
                  min(2.,(t['seconds']-t['progress_s'])/300),t['assigned']/10,t['arrived']/10,
                  float(t['state']=='done')])
    for r in robots:
        for i in range(actions.max_tasks):
            t=obs['tasks'].get(str(i))
            v.append(min((duration(r['xy'],p) for p in t['work_positions']),default=1.) if t else 1.)
    v.extend([len(obs['stations'][0]['queue'])/len(robots),cfg.get('fire_growth_per_s',0.)])
    if cfg.get('enable_team_release'):
        for i in range(actions.max_tasks):
            j=obs['tasks'].get(str(i),{});since=j.get('waiting_since')
            v.extend([(obs['time_s']-since)/h if since is not None else 0.,
                      min(1.,actions.quorum_eta(obs,str(i))/h) if j else 1.,
                      max(0.,j.get('retry_after_s',0.)-obs['time_s'])/h])
    return np.asarray(v,dtype=np.float32)
