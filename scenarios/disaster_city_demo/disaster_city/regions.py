"""Public-state region exploration and distance-based cooperative allocation BT."""
import math
from .allocation import TeamActions
from webots_ros2_limo.exploration_bt import Leaf, sequence, Status


class RegionDistancePolicy:
    policy_name = 'REGION DISTANCE BT | explore + minimum teams'

    def __init__(self, grid, cfg):
        self.grid = grid
        # The allocator receives no private task positions, identities or counts.
        self.cfg = {k: v for k, v in cfg.items() if k != 'tasks'}
        self.helpers = TeamActions(grid, {**self.cfg, 'tasks': []})
        self.owners = {}
        self.tree = sequence('RegionAllocationBT',
            Leaf('BatteryReserve', self.safety),
            Leaf('NearestFeasibleMinimumTeams', self.teams),
            Leaf('ContinueRegionThenNearestRegion', self.explore))

    def blocked(self, r, p):
        return any(b['until'] > self.obs['time_s'] and math.dist(b['xy'], p) < .4
                   for b in r.get('blocked_targets', []))

    def decide(self, obs):
        self.obs = obs
        self.proposals = []
        self.busy = set()
        self.tree.tick()
        return self.proposals

    def safety(self):
        self.proposals = self.helpers.safety(self.obs)
        self.busy = {p[0] for p in self.proposals}
        self.pool = [r for r in self.obs['robots'] if r['id'] not in self.busy
                     and r['role'] in ('idle', 'survey') and r['ready']
                     and r['cooldown'] <= self.obs['time_s']]
        return Status.SUCCESS

    def teams(self):
        obs = self.obs
        charger = obs['stations'][0]['xy']
        speed, rate = self.cfg['speed_mps'], self.cfg['battery_rates']
        remaining = len(set(obs['surveyed'])|set(obs.get('survey_excluded',[]))) < len(obs['survey'])
        reserve = self.cfg.get('minimum_explorers', 2) if remaining else 0
        pending = {k: j for k, j in obs['tasks'].items() if j['state'] != 'done'
                   and j.get('retry_after_s', 0) <= obs['time_s']}
        # Recompute feasible teams after each dispatch; rank by final arrival distance.
        while pending:
            options = []
            for jid, j in pending.items():
                existing = [r for r in obs['robots'] if r['role'] == 'work'
                            and r['task'] == jid and r['id'] not in self.busy]
                missing = max(0, j['minimum'] - len(existing))
                if not missing or len(self.pool) - missing < reserve:
                    continue
                slots = [s for s in range(j['maximum']) if s not in {r['slot'] for r in existing}]
                pool, crew, distances = list(self.pool), [], []
                for _ in range(missing):
                    edges = []
                    for r in pool:
                        for s in slots:
                            p = j['work_positions'][s]
                            if self.blocked(r, p): continue
                            d = self.grid.distance(r['xy'], p)
                            back = self.grid.distance(p, charger)
                            work = j['seconds'] - j['progress_s']
                            if j['kind'] == 'fire': work += d / speed * self.cfg.get('fire_growth_per_s', 0)
                            need = (d + back) / speed * rate['move'] + work * rate['work'] + self.cfg['reserve'] + 5
                            if math.isfinite(need) and r['battery'] >= need:
                                edges.append((d, r['id'], s, r, p))
                    if not edges: break
                    d, _, s, r, p = min(edges, key=lambda x: x[:3])
                    crew.append((r['id'], 'work', p, jid, s)); distances.append(d)
                    pool.remove(r); slots.remove(s)
                if len(crew) == missing:
                    options.append((max(distances), sum(distances), jid, crew))
            if not options: break
            _, _, jid, crew = min(options, key=lambda x: x[:3])
            self.proposals.extend(crew)
            ids = {p[0] for p in crew}; self.busy.update(ids)
            self.pool = [r for r in self.pool if r['id'] not in ids]
            for i in ids: self.owners.pop(i, None)
            pending.pop(jid)
        return Status.SUCCESS

    def explore(self):
        obs = self.obs
        sites = obs['survey']; visited = set(obs['surveyed']) | set(obs.get('survey_excluded',[]))
        regions = {z['id']: [i for i in z['sites'] if i not in visited] for z in obs['regions']}
        self.owners = {i: z for i, z in self.owners.items() if regions.get(z)
                       and any(r['id'] == i for r in self.pool)}
        reserved = {tuple(r['target']) for r in self.pool if r['role'] == 'survey' and r['target']}
        charger = obs['stations'][0]['xy']
        for r in self.pool:
            if r['role'] != 'idle': continue
            options = []
            for z, indices in regions.items():
                for index in indices:
                    p = sites[index]
                    if tuple(p) in reserved or self.blocked(r, p): continue
                    d = self.grid.distance(r['xy'], p)
                    back = self.grid.distance(p, charger)
                    need = self.cfg['reserve'] + 5 + (d + back) / self.cfg['speed_mps'] * self.cfg['battery_rates']['move']
                    if not math.isfinite(need) or r['battery'] < need: continue
                    # Keep a region until complete; distribute initial explorers over regions.
                    priority = 0 if self.owners.get(r['id']) == z else 1 if z not in self.owners.values() else 2
                    options.append((priority, d, index, z))
            if options:
                _, _, index, z = min(options)
                p = sites[index]; self.owners[r['id']] = z; reserved.add(tuple(p))
                self.proposals.append((r['id'], 'survey', p, None, None))
            elif r['battery'] < 90 and (len(visited) < len(sites) or any(j['state'] != 'done' for j in obs['tasks'].values())):
                self.proposals.append((r['id'], 'charge_request', None, None, None))
        return Status.SUCCESS
