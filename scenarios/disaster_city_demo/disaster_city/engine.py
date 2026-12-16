"""Authoritative task/energy simulation; assignment is supplied externally."""
import copy
import math


class Mission:
    def __init__(self, cfg, grid, perception_grid=None):
        self.cfg,self.grid=cfg,grid
        self.perception_grid=perception_grid or grid
        self.pair = None
        self.time=0.;self.phase='PREPARING';self.jobs={};self.surveyed=set()
        self.events=[];self.queue=[];self.charge_owner=None
        self.survey_excluded=set();self.exclusion_at=-1e9
        if cfg.get('tasks_known',False):
            self.jobs={str(i):{**copy.deepcopy(t),'progress_s':0.,'state':'pending',
                'assigned':0,'arrived':0,'working':0,'base_seconds':t['seconds'],
                'growth_s':0.} for i,t in enumerate(cfg['tasks'])}
        self.robots=[dict(id=i,name=f'robot{i+1}',xy=[float(v) for v in p],yaw=0.,speed=0.,
                          battery=cfg['initial_battery'][i],role='idle',state='idle',
                          target=None,task=None,slot=None,version=0,ready=False,nav_status='idle',
                          cooldown=0.) for i,p in enumerate(cfg['starts'])]

    def event(self,kind,**data):
        self.events.append(dict(time_s=round(self.time,2),kind=kind,**data))

    def pose(self,i,xy,yaw,speed):
        r=self.robots[i];r.update(xy=[float(v) for v in xy],yaw=float(yaw),speed=float(abs(speed)),ready=True)

    def assign(self,i,role,target=None,task=None,slot=None):
        r=self.robots[i]
        bounds=self.cfg.get('robot_goal_bounds',{}).get(str(i))
        if target is not None and bounds is not None:
            if not (bounds[0]+.34<=target[0]<=bounds[2]-.34 and bounds[1]+.34<=target[1]<=bounds[3]-.34):
                self.event('outside_region_rejected',robot=i,target=target);return
        if target is not None and str(i) in self.cfg.get('robot_navigation_maps',{}):
            if not math.isfinite(self.grid.for_robot(i,self.cfg).distance(r['xy'],target)):
                self.event('physical_route_rejected',robot=i,target=target);return
        if r['role']==role and r['target']==target and r['task']==task:return
        old=r['role'];r.update(role=role,target=target,task=task,slot=slot,
                              version=r['version']+1,nav_status='pending' if target else 'idle')
        self.event('assignment',robot=i,previous=old,role=role,task=task)

    def charge(self,i):
        if i not in self.queue:self.queue.append(i)
        if self.charge_owner==i:return
        target=self.cfg.get('queue_positions', [[-16.,-11.+2.*k] for k in range(len(self.robots))])[i]
        self.assign(i,'queue',target)

    def release_team(self,jid):
        """Cancel an unproductive gathering; preserve completed work and fire growth."""
        job=self.jobs.get(jid)
        if not job or job['state'] in ('working','done'):return
        crew=[r for r in self.robots if r['role']=='work' and r['task']==jid]
        if not crew:return
        for r in crew:self.assign(r['id'],'idle')
        job.update(assigned=0,arrived=0,working=0,waiting_since=None,
                   retry_after_s=self.time+self.cfg.get('team_retry_delay_s',30.))
        self.event('team_released',task=jid,robots=[r['id'] for r in crew])

    def failed(self,i,version):
        r=self.robots[i]
        if r['version']!=version:return
        self.event('navigation_failed',robot=i,role=r['role'])
        if i in self.queue:self.queue.remove(i)
        if self.charge_owner==i:self.charge_owner=None
        # Navigation failures may be transport interruptions. Let the next
        # allocation cycle reconsider the goal without a spatial blacklist.
        r.pop('blocked_targets',None)
        r['cooldown']=self.time
        self.assign(i,'idle')

    def discover(self, index, source, robot=None):
        key=str(index)
        if key in self.jobs:return False
        task=self.cfg['tasks'][index]
        growth=self.time*self.cfg.get('fire_growth_per_s',0.) if task['kind']=='fire' else 0.
        self.jobs[key]={**copy.deepcopy(task),'progress_s':0.,'state':'pending',
                       'assigned':0,'arrived':0,'working':0,'base_seconds':task['seconds'],
                       'seconds':task['seconds']+growth,'growth_s':growth}
        self.event('discovered',task=key,kind_name=task['kind'],source=source,robot=robot)
        return True

    def waiting_for_pair(self, robot):
        if self.pair is None or robot['id'] != 0 or robot['target'] is None:
            return False
        return (robot['nav_status'] not in ('arrived', 'work_area')
                or not self.pair.arrived(robot))

    def in_work_area(self,r):
        job=self.jobs.get(r.get('task'))
        if not job or r['role']!='work':return False
        radius=job.get('work_zone_radius')
        if radius is None:
            return r['target'] is not None and math.dist(r['xy'],r['target'])<.32
        if job.get('require_assigned_slot'):
            slot=r.get('slot')
            if slot is None or not 0<=slot<len(job['work_positions']):return False
            p=job['work_positions'][slot]
            return math.dist(r['xy'],p)<=radius and self.perception_grid.visible(r['xy'],p)
        # Union of accessible service surfaces; never count across an obstacle.
        return any(math.dist(r['xy'],p)<=radius and self.perception_grid.visible(r['xy'],p)
                   for p in job['work_positions'])

    def advance(self,dt):
        if self.phase!='RUNNING':return
        self.time+=dt
        # Only physical, current poses can discover sites. The planner never sees cfg.tasks.
        for i,xy in enumerate(self.cfg['survey']):
            if i not in self.surveyed and any(r['ready'] and math.dist(r['xy'],xy)<=self.cfg['discovery_radius']
                      and self.perception_grid.visible(r['xy'],xy) for r in self.robots):
                self.surveyed.add(i);self.event('surveyed',site=i)
                for j,t in enumerate(self.cfg['tasks']):
                    if not self.cfg.get('yolo_discovery') and not self.cfg.get('regional_exploration') and str(j) not in self.jobs and math.dist(t.get('survey_xy',t['xy']),xy)<.01:
                        self.jobs[str(j)]={**copy.deepcopy(t),'progress_s':0.,'state':'pending',
                                          'assigned':0,'arrived':0,'working':0}
                        self.event('discovered',task=str(j),kind_name=t['kind'])
        if self.cfg.get('regional_exploration') and not self.cfg.get('yolo_discovery'):
            for j,t in enumerate(self.cfg['tasks']):
                if str(j) in self.jobs: continue
                # Detection anchors represent visible approach surfaces, not allocator goals.
                anchors=t.get('detection_points',t.get('work_positions',[t['xy']]))
                if any(r['ready'] and math.dist(r['xy'],p)<=self.cfg['task_detection_radius']
                       and self.perception_grid.visible(r['xy'],p) for r in self.robots for p in anchors):
                    growth=(self.time-dt)*self.cfg.get('fire_growth_per_s',0.) if t['kind']=='fire' else 0.
                    self.jobs[str(j)]={**copy.deepcopy(t),'progress_s':0.,'state':'pending',
                        'assigned':0,'arrived':0,'working':0,'base_seconds':t['seconds'],
                        'seconds':t['seconds']+growth,'growth_s':growth}
                    self.event('discovered',task=str(j),kind_name=t['kind'])
        if self.cfg.get('prior_excludes_incidents'):
            for i,p in enumerate(self.cfg['survey']):
                cell=self.grid.cell(p)
                if i not in self.surveyed and self.grid.free.getpixel(cell)<=200:
                    self.surveyed.add(i);self.event('survey_obstructed',site=i)
        if self.cfg.get('prior_excludes_incidents') and self.time-self.exclusion_at>=5.:
            self.exclusion_at=self.time
            for i,p in enumerate(self.cfg['survey']):
                if i in self.surveyed:continue
                # A closed observed obstacle boundary can enclose an unseen interior.
                # Report such points as excluded, never as physically visited.
                reachable=math.isfinite(self.grid.distance(self.cfg['charge_xy'],p)) or any(
                    r['ready'] and math.isfinite(self.grid.distance(r['xy'],p)) for r in self.robots)
                if not reachable:self.survey_excluded.add(i)
                else:self.survey_excluded.discard(i)
        for r in self.robots:
            if r['role']=='survey' and any(i in self.surveyed|self.survey_excluded and math.dist(r['target'],p)<.01
                                         for i,p in enumerate(self.cfg['survey'])):
                self.assign(r['id'],'idle')
        if self.charge_owner is None and self.queue:
            self.charge_owner=self.queue[0]
            self.assign(self.charge_owner,'charge',self.cfg['charge_xy'])
        for r in self.robots:
            at=(self.in_work_area(r) if r['role']=='work' else r['target'] is not None and math.dist(r['xy'],r['target'])<.32) and r['speed']<.045
            if self.waiting_for_pair(r):
                at = False
            r['state']=('gathering' if r['role']=='work' else 'queued' if r['role']=='queue' else
                        'charging' if r['role']=='charge' and self.charge_owner==r['id'] else r['role']) if at else (
                        'moving' if r['target'] is not None else 'idle')
        for jid,j in self.jobs.items():
            if j['state']=='done':continue
            assigned=[r for r in self.robots if r['task']==jid and r['role']=='work']
            arrived=[r for r in assigned if r['state']=='gathering']
            j.update(assigned=len(assigned),arrived=len(arrived),working=0)
            if len(arrived)>=j['minimum']:
                if j['state']!='working':self.event('started' if j['progress_s']==0 else 'resumed',task=jid)
                j['state']='working';j['working']=len(arrived)
                j['progress_s']=min(j['seconds'],j['progress_s']+dt*(1.+.5*(len(arrived)-j['minimum'])))
                escalation=j.get('crew_escalation')
                if escalation and j['progress_s']>=escalation['progress_s']:
                    j['work_positions'].append(escalation['work_position'])
                    j.update(progress_s=escalation['progress_s'],minimum=2,maximum=2,
                             escalated=True,state='paused',working=0)
                    del j['crew_escalation']
                    self.event('fire_escalated',task=jid,progress_s=round(j['progress_s'],2),
                               required_robots=j['minimum'],robots=[r['id'] for r in arrived])
                    continue
                for r in arrived:r['state']='working'
            else:
                if j['state']=='working':
                    j['state']='paused';self.event('paused',task=jid)
                if j['kind']=='fire':
                    growth=self.cfg.get('fire_growth_per_s',0.)*dt
                    j['seconds']+=growth;j['growth_s']=j.get('growth_s',0.)+growth
        if self.cfg.get('enable_team_release',False):
            for j in self.jobs.values():
                if 0<j['arrived']<j['minimum'] and j['state'] not in ('working','done'):
                    if j.get('waiting_since') is None:j['waiting_since']=self.time
                else:j['waiting_since']=None
        rate=self.cfg['battery_rates']
        for r in self.robots:
            if r['state']=='charging':
                r['battery']=min(100.,r['battery']+rate['charge']*dt)
                if r['battery']>=92.:
                    self.queue.remove(r['id']);self.charge_owner=None
                    self.assign(r['id'],'idle');self.event('charged',robot=r['id'])
            else:
                mode='work' if r['state']=='working' else 'move' if r['state']=='moving' else 'idle'
                r['battery']=max(0.,r['battery']-rate[mode]*dt)
                if r['battery']<=0:self.phase='BATTERY_FAILURE'
        for jid,j in self.jobs.items():
            if j['state']!='done' and j['progress_s']>=j['seconds']:
                j.update(state='done',assigned=0,arrived=0,working=0);self.event('completed',task=jid)
                for r in self.robots:
                    if r['task']==jid:self.assign(r['id'],'idle')
        # Completion uses observed coverage, never the private number of hidden jobs.
        if (not (self.cfg.get('yolo_discovery') or self.cfg.get('require_all_tasks')) or len(self.jobs)==len(self.cfg['tasks'])) and len(self.surveyed|self.survey_excluded)==len(self.cfg['survey']) and all(j['state']=='done' for j in self.jobs.values()):
            if self.cfg.get('course_search'):
                for robot in self.robots:
                    self.assign(robot['id'], 'idle')
            self.phase='COMPLETE';self.event('mission_complete')
        elif self.time>=self.cfg['horizon_s']:self.phase='TIME_LIMIT'

    def observe(self):
        return copy.deepcopy(dict(time_s=round(self.time,2),phase=self.phase,policy=getattr(self,'policy_name','baseline'),
            localization='simulator pose + wheel odometry (not SLAM)',robots=self.robots,tasks=self.jobs,
            surveyed=sorted(self.surveyed),survey_excluded=sorted(self.survey_excluded),survey=self.cfg['survey'],
            regions=[{**z,'visited':sum(i in self.surveyed for i in z['sites']),
                      'excluded':sum(i in self.survey_excluded for i in z['sites']),'total':len(z['sites'])} for z in self.cfg.get('regions',[])],
            stations=[dict(xy=self.cfg['charge_xy'],slots=1,occupants=[] if self.charge_owner is None else [self.charge_owner],queue=self.queue)],
            events=self.events[-15:]))
