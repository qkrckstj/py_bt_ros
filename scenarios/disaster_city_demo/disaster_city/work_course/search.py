"""Shared mission BT for Webots, mixed reality, and scan-replay evaluation."""
import math
from webots_ros2_limo.exploration_bt import Leaf, sequence, Status
from . import EXIT_ARRIVAL_RADIUS
from .policy import CoursePPO
from .gate import three_robot_course


# A short approach segment often ends before the controller can settle.
MIN_APPROACH_DISTANCE = .25


class Search:
    def __init__(self, mission):
        self.mission = mission
        self.grid = mission.grid
        self.policy = CoursePPO(self.grid, mission.cfg)
        self.blocked = []
        self.survey_wait = set()
        self.next_decision = 0.
        # Only the doorway is exclusive. An outdoor robot can search independently.
        self.exit_order = mission.cfg.get('exit_order', [0,1])
        doorway = [[1.45,.54],[1.10,.23],[.78,.075],[.39,.05]]
        self.exit_routes = [doorway + [([-.45,.65] if i==self.exit_order[0] else [.05,.92])]
                            for i in range(2)]
        if mission.cfg.get('starts_outside'):
            self.exit_routes = [[], []]
        self.phase2 = mission.cfg.get('phase2_manual_start', False)
        if self.phase2 and not mission.cfg.get('merge_gate'):
            first = 3
            if mission.cfg.get('phase2_paired'):
                # From deeper in the room, align at the existing doorway approach
                # before turning through the narrow opening. Never backtrack.
                start = mission.cfg['starts'][0]
                for i in (1, 2):
                    if (start[0] > doorway[i][0] + EXIT_ARRIVAL_RADIUS
                            and math.dist(start, doorway[i]) > MIN_APPROACH_DISTANCE):
                        first = i
                        break
            self.exit_routes[0] = doorway[first:] + [[-.75,.70]]
        self.gate = None
        if mission.cfg.get('merge_gate'):
            from .merge import GatePassage
            self.gate = GatePassage(mission)
            self.exit_order = list(reversed(range(len(mission.robots))))
        self.exit_steps = [0,0]
        self.tree = sequence('Course search', Leaf('Release outdoor robots',self.leave_room), Leaf('Find visible person or fire',self.detect),
                             Leaf('Select search or service goal with PPO',self.allocate))

    def exited(self,i):
        if self.gate:
            return self.gate.cleared[i]
        return self.exit_steps[i]==len(self.exit_routes[i])

    def is_door_waypoint(self, target):
        if self.gate:
            return not self.exited(0) and self.gate.phase != 'blocked'
        # Exclude the final outdoor stop and all subsequent survey/work goals.
        step = self.exit_steps[0]
        route = self.exit_routes[0]
        return step < len(route) - 1 and route[step] == target

    def next_exit_waypoint(self, i, xy):
        route, steps = ((self.gate.routes, self.gate.steps) if self.gate
                        else (self.exit_routes, self.exit_steps))
        return next((point for point in route[i][steps[i]:]
                     if math.dist(xy, point) > EXIT_ARRIVAL_RADIUS), None)

    def leave_room(self):
        if self.gate:
            if self.gate.tick():
                return Status.SUCCESS
            return Status.RUNNING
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
                if m.waiting_for_pair(r):
                    return Status.RUNNING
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
        if self.gate and not self.exited(r['id']):
            if self.gate.problems[r['id']]:
                return self.gate.problems[r['id']]
            if r['id'] == self.gate.yielding:
                return '바깥쪽으로 양보하며 이동'
            return '좁은 통로 통과' if r['id'] else '통로 진입'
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
        if r['role'] == 'idle' and r['id'] in self.survey_wait:
            return '안전하게 갈 수 있는 추가 탐색지 확인 중'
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
        self.survey_wait.clear()
        self.blocked=[(t,p) for t,p in self.blocked if t>m.time]
        outdoor=[r for r in m.robots if self.exited(r['id'])]
        for r in outdoor:
            if m.waiting_for_pair(r):
                continue
            if r['role']=='survey' and (math.dist(r['xy'],r['target'])<.13 or r['nav_status']=='arrived'):
                self.blocked.append((m.time+15,r['target']))
                m.assign(r['id'],'idle')
        if any(j['state']!='done' for j in m.jobs.values()):
            obs=m.observe()
            for r in obs['robots']:
                r['ready']=r['ready'] and self.exited(r['id']) and not m.waiting_for_pair(r)
            self.reserve_exit(obs)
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
        if self.gate:
            for robot in deferred:
                if not self.assign_fallback_survey(robot, outdoor):
                    self.survey_wait.add(robot['id'])
        elif deferred and not any(r['role']=='survey' for r in outdoor):
            self.assign_survey(deferred[0], outdoor)
        return Status.SUCCESS

    def reserve_exit(self, obs):
        # Do not immediately route a robot back into its peer's exit lane.
        if not self.gate or all(self.gate.cleared):
            return
        from .gate import SEPARATION
        pending = [p for i, clear in enumerate(self.gate.cleared)
                   if not clear for p in self.gate.remaining(i)]
        obs['tasks'] = {k:j for k,j in obs['tasks'].items()
                        if all(math.dist(p,q) >= SEPARATION + EXIT_ARRIVAL_RADIUS
                               for p in j.get('work_positions', [j['xy']]) for q in pending)}

    def assign_survey(self, robot, outdoor, side=None):
        m=self.mission
        avoid=[r['target'] for r in m.robots if r['target']]+[p for _,p in self.blocked]
        avoid.extend(job['xy'] for job in m.jobs.values() if job['state']!='done')
        obs=m.observe()
        for r in obs['robots']:
            i=r['id']
            r['ready']=r['ready'] and i==robot['id']
            if not self.exited(i):
                avoid.extend(self.gate.remaining(i) if self.gate else self.exit_routes[i][self.exit_steps[i]:])
        self.reserve_exit(obs)
        sites=self.grid.sites(outdoor,avoid,robot_id=robot['id'],side=side,
                              minimum_y=self.exit_survey_minimum())
        if not sites:
            return False
        proposals=self.policy.decide(obs,sites)
        self.dispatch(proposals)
        return bool(proposals)

    def exit_survey_minimum(self):
        if self.gate and not all(self.gate.cleared):
            from .merge import CLEAR
            return CLEAR[1] - .2
        if self.gate and self.mission.cfg.get('phase2_paired') and three_robot_course(self.mission.cfg):
            # Don't send the physical LIMO back through the narrow gate
            # to inspect a leftover patch of floor in the starting area.
            from .gate import WALL_Y
            return WALL_Y + .28
        return None

    def assign_fallback_survey(self, robot, outdoor):
        """Release the territory preference while keeping path clearance."""
        from .gate import SEPARATION, WALL_Y
        m = self.mission
        original = robot['xy']
        peers = [other for other in m.robots if other['id'] != robot['id'] and other['ready']]
        reserved = [p for other in peers for p in (other['xy'], other['target']) if p]
        reserved.extend(p for i, clear in enumerate(self.gate.cleared)
                        if not clear for p in self.gate.remaining(i))
        reserved.extend(p for _,p in self.blocked)
        reserved.extend(p for job in m.jobs.values() if job['state'] != 'done'
                        for p in job.get('work_positions', [job['xy']]))
        # Apply the gate boundary before ranking, so usable sites cannot be
        # crowded out by higher-ranked goals on the other side of the wall.
        minimum_y = self.exit_survey_minimum() or WALL_Y + .28
        recheck = three_robot_course(m.cfg) and all(self.gate.cleared)
        sites = self.grid.sites(outdoor, reserved, robot_id=robot['id'],
                                minimum_y=minimum_y, share_territory=True, recheck=recheck)
        for point in sites:
            if math.dist(point, original) < .35:
                continue
            path = self.grid.path(original, point)
            if not path or any(p[1] < min(original[1], minimum_y)-.1 for p in path):
                continue
            # Give stationary peers and approaching peers room. Allow a
            # robot already close to a peer to move away from it.
            if any(math.dist(p, other['xy']) < min(SEPARATION, math.dist(original, other['xy']))-.02
                   for p in path for other in peers):
                continue
            if any(math.dist(point, p) < SEPARATION for p in reserved):
                continue
            m.assign(robot['id'], 'survey', point)
            m.event('fallback_survey', robot=robot['id'], target=point)
            return True
        return False

    def dispatch(self,proposals):
        for proposal in proposals:
            self.mission.assign(*proposal)
            self.mission.event('policy_action', action=int(self.policy.last_action),
                               robot=proposal[0], role=proposal[1], target=proposal[2])
