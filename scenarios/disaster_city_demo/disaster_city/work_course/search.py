"""Shared mission BT for Webots, mixed reality, and scan-replay evaluation."""
import math
from webots_ros2_limo.exploration_bt import Leaf, sequence, Status
from . import EXIT_ARRIVAL_RADIUS
from .policy import CoursePPO


class Search:
    def __init__(self, mission):
        self.mission = mission
        self.grid = mission.grid
        self.policy = CoursePPO(self.grid, mission.cfg)
        self.blocked = []
        self.next_decision = 0.
        # Only the doorway is exclusive. An outdoor robot can search independently.
        self.exit_order = mission.cfg.get('exit_order', [0,1])
        doorway = [[1.45,.54],[1.10,.23],[.78,.075],[.39,.05]]
        self.exit_routes = [doorway + [([-.45,.65] if i==self.exit_order[0] else [.05,.92])]
                            for i in range(2)]
        if mission.cfg.get('starts_outside'):
            self.exit_routes = [[], []]
        self.phase2 = mission.cfg.get('phase2_manual_start', False)
        if self.phase2:
            self.exit_routes[0] = doorway[3:] + [[-.75,.70]]
        self.exit_steps = [0,0]
        self.tree = sequence('Course search', Leaf('Release outdoor robots',self.leave_room), Leaf('Find visible person or fire',self.detect),
                             Leaf('Select search or service goal with PPO',self.allocate))

    def exited(self,i):
        return self.exit_steps[i]==len(self.exit_routes[i])

    def next_exit_waypoint(self, i, xy):
        return next((point for point in self.exit_routes[i][self.exit_steps[i]:]
                     if math.dist(xy, point) > EXIT_ARRIVAL_RADIUS), None)

    def leave_room(self):
        m=self.mission
        for i in self.exit_order:
            r,route=m.robots[i],self.exit_routes[i]
            while self.exit_steps[i]<len(route):
                p=route[self.exit_steps[i]]
                # Release as soon as the robot clears the door onto observed floor.
                outside=False
                if self.exit_steps[i]==len(route)-1 and r['ready'] and (not self.phase2 or i==1):
                    x,y=r['xy']
                    col,row=self.grid.cell(r['xy'])
                    outside=(x<=.39 and y>=.42 and not self.grid.room[row,col]
                             and self.grid.pixels[row,col]>240)
                if outside or math.dist(r['xy'],p)<=EXIT_ARRIVAL_RADIUS:
                    self.exit_steps[i]+=1
                    m.assign(i,'idle')
                    if self.exited(i):
                        m.event('room_exited',robot=i,xy=list(r['xy']))
                        self.next_decision=m.time
                    continue
                if r['ready'] and math.isfinite(self.grid.distance(r['xy'],p)):
                    m.assign(i,'survey',p)
                return Status.SUCCESS if self.exited(self.exit_order[0]) else Status.RUNNING
        return Status.SUCCESS

    def activity(self,r):
        m=self.mission
        if m.phase=='PREPARING':return '센서·Nav2 연결 대기'
        if m.phase=='WAITING_FOR_START':return '2단계 시작 명령 대기'
        if m.phase=='COMPLETE':return '바깥 임무 완료'
        if m.phase!='RUNNING':return m.phase
        if not self.exited(r['id']):
            if r['id']!=self.exit_order[0] and not self.exited(self.exit_order[0]):
                return '출구 순서 대기'
            return '방 밖으로 이동' if r['target'] else '출구 경로 확인'
        if r['role']=='work':
            job=m.jobs[r['task']]
            if job.get('escalated') and job['state']=='paused':
                return '화재 확대 · 지원 리모 대기' if r['state']=='gathering' else '확대 화재 지원 위치로 이동'
            action='사람 구조' if job['kind']=='person' else '화재 진화'
            return action+' 중' if r['state']=='working' else action+' 위치로 이동'
        return '바깥 매핑·사람/불 탐색' if r['role']=='survey' else '다음 PPO 배정 대기'

    def detect(self):
        m=self.mission
        for i,task in enumerate(m.cfg['tasks']):
            if str(i) in m.jobs:
                continue
            for r in m.robots:
                if r['id'] in m.cfg.get('camera_robots', ()) or not self.exited(r['id']) or not r['ready']:
                    continue
                if task['kind']=='fire' and m.cfg.get('simulated_scan_fire_detection'):
                    seen=self.grid.scanned_by(task['xy'],r['id'])
                    source='simulated_scan_coverage'
                else:
                    seen=math.dist(r['xy'],task['xy'])<=.95 and self.grid.visible(r['xy'],task['xy'])
                    source='simulated_range_and_visibility'
                if seen:
                    m.discover(i,source,r['id'])
                    self.next_decision=m.time
                    break
        return Status.SUCCESS

    def allocate(self):
        m=self.mission
        if m.phase!='RUNNING' or m.time<self.next_decision:
            return Status.SUCCESS
        self.next_decision=m.time+1.
        self.blocked=[(t,p) for t,p in self.blocked if t>m.time]
        outdoor=[r for r in m.robots if self.exited(r['id'])]
        for r in outdoor:
            if r['role']=='survey' and (math.dist(r['xy'],r['target'])<.13 or r['nav_status']=='arrived'):
                self.blocked.append((m.time+15,r['target']))
                m.assign(r['id'],'idle')
        if any(j['state']!='done' for j in m.jobs.values()):
            obs=m.observe()
            for r in obs['robots']:
                r['ready']=r['ready'] and self.exited(r['id'])
            assignment=self.policy.decide(obs,[],fire_only=True) or self.policy.decide(obs,[])
            if assignment:
                self.dispatch(assignment)
        deferred = []
        split = m.cfg.get('survey_split_x')
        for r in outdoor:
            if not r['ready'] or r['role']!='idle':
                continue
            side = None if split is None else (split, r['id']==self.exit_order[0])
            if not self.assign_survey(r, outdoor, side):
                deferred.append(r)

        # Free up the other side when nobody is surveying. Avoid sending an
        # idle robot behind a peer with an active search goal.
        if deferred and not any(r['role']=='survey' for r in outdoor):
            self.assign_survey(deferred[0], outdoor)
        return Status.SUCCESS

    def assign_survey(self, robot, outdoor, side=None):
        m=self.mission
        avoid=[r['target'] for r in m.robots if r['target']]+[p for _,p in self.blocked]
        avoid.extend(job['xy'] for job in m.jobs.values() if job['state']!='done')
        obs=m.observe()
        for r in obs['robots']:
            i=r['id']
            r['ready']=r['ready'] and i==robot['id']
            if not self.exited(i):
                avoid.extend(self.exit_routes[i][self.exit_steps[i]:])
        sites=self.grid.sites(outdoor,avoid,robot_id=robot['id'],side=side)
        if not sites:
            return False
        proposals=self.policy.decide(obs,sites)
        self.dispatch(proposals)
        return bool(proposals)

    def dispatch(self,proposals):
        for proposal in proposals:
            self.mission.assign(*proposal)
            self.mission.event('policy_action', action=int(self.policy.last_action),
                               robot=proposal[0], role=proposal[1], target=proposal[2])
