"""Shared mission BT for Webots, mixed reality, and scan-replay evaluation."""
import math
from webots_ros2_limo.exploration_bt import Leaf, sequence, Status
from .policy import CoursePPO


class Search:
    def __init__(self, mission):
        self.mission = mission
        self.grid = mission.grid
        self.policy = CoursePPO(self.grid, mission.cfg)
        self.blocked = []
        self.next_decision = 0.
        self.tree = sequence('Course search', Leaf('Find visible person or fire',self.detect),
                             Leaf('Select search or service goal with PPO',self.allocate))

    def detect(self):
        m=self.mission
        for i,task in enumerate(m.cfg['tasks']):
            if str(i) in m.jobs:
                continue
            for r in m.robots:
                if r['ready'] and math.dist(r['xy'],task['xy'])<=.95 and self.grid.visible(r['xy'],task['xy']):
                    m.discover(i,'simulated_range_and_visibility',r['id'])
                    self.next_decision=m.time
                    break
        return Status.SUCCESS

    def allocate(self):
        m=self.mission
        if m.time<self.next_decision:
            return Status.SUCCESS
        self.next_decision=m.time+1.
        self.blocked=[(t,p) for t,p in self.blocked if t>m.time]
        for r in m.robots:
            if r['role']=='survey' and (math.dist(r['xy'],r['target'])<.13 or r['nav_status']=='arrived'):
                self.blocked.append((m.time+15,r['target']))
                m.assign(r['id'],'idle')
        for _ in m.robots:
            if not any(r['ready'] and r['role']=='idle' for r in m.robots):
                break
            avoid=[r['target'] for r in m.robots if r['target']]+[p for _,p in self.blocked]
            for job in m.jobs.values():
                if job['state']!='done':
                    avoid.append(job['xy'])
            sites=self.grid.sites(m.robots,avoid)
            proposals=self.policy.decide(m.observe(),sites)
            if not proposals:
                break
            for proposal in proposals:
                m.assign(*proposal)
                m.event('policy_action',action=int(self.policy.last_action),robot=proposal[0])
        return Status.SUCCESS
