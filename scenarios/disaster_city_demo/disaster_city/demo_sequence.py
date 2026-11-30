"""Opt-in presentation sequence; normal PPO runs do not use this wrapper."""
import copy
import math
from .allocation import TeamActions


class RealDebrisFirst:
    policy_name = 'PPO + demo sequence | real debris, then paired fire'

    def __init__(self, delegate, grid, cfg):
        self.delegate = delegate
        self.actions = TeamActions(grid, cfg)
        self.real = cfg['physical_robot_index']
        self.debris = str(next(i for i, t in enumerate(cfg['tasks'])
                               if t.get('mr_area') and t['kind'] == 'small_debris'))
        self.fire = str(next(i for i, t in enumerate(cfg['tasks'])
                             if t.get('mr_area') and t['kind'] == 'fire'))
        self.helper = None

    def fire_options(self, obs, helper):
        restricted = copy.deepcopy(obs)
        job = restricted['tasks'][self.fire]
        job.update(eligible_robots=[self.real, helper], maximum=2)
        options = self.actions.candidates(restricted)
        return [p for p in options.values() if p and all(x[1] == 'work' and x[3] == self.fire for x in p)]

    def decide(self, obs):
        # Reserve one virtual partner before other tasks recruit the fleet.
        if self.helper is None and obs['tasks'][self.fire]['state'] != 'done':
            choices = []
            for robot in obs['robots']:
                if robot['id'] == self.real:
                    continue
                for proposal in self.fire_options(obs, robot['id']):
                    if {p[0] for p in proposal} != {self.real, robot['id']}:
                        continue
                    cost = sum(self.actions.distance(obs['robots'][i], obs['robots'][i]['xy'], target)
                               for i, _, target, _, _ in proposal)
                    choices.append((cost, robot['id']))
            if choices:
                self.helper = min(choices)[1]
        active = obs['tasks'][self.fire]['state'] != 'done'
        reserved = {self.real, self.helper} if active else set()
        public = copy.deepcopy(obs)
        for jid in (self.fire, self.debris):
            public['tasks'][jid]['eligible_robots'] = []
        for robot in public['robots']:
            if robot['id'] in reserved:
                robot['ready'] = False
        # Exclude release actions on the scripted pair as well as new dispatches.
        for jid in (self.fire, self.debris):
            public['tasks'][jid]['waiting_since'] = None
        result = [p for p in self.delegate.decide(public)
                  if p[0] not in reserved and p[3] not in (self.fire, self.debris)]
        safe = [p for p in self.actions.safety(obs) if p[0] in reserved]
        if safe:
            return result + safe
        if obs['tasks'][self.debris]['state'] != 'done':
            manual = copy.deepcopy(obs)
            manual['tasks'][self.debris]['eligible_robots'] = [self.real]
            options = self.actions.candidates(manual)
            choices = [p for p in options.values() if p and all(x[0] == self.real and x[1] == 'work'
                       and x[3] == self.debris for x in p)]
        elif active and self.helper is not None:
            choices = self.fire_options(obs, self.helper)
        else:
            choices = []
        if choices:
            result += min(choices, key=lambda p: sum(
                self.actions.distance(obs['robots'][i], obs['robots'][i]['xy'], target)
                for i, _, target, _, _ in p))
        return result
