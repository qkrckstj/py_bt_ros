"""Short outdoor passing manoeuvres for the three-robot simulation."""
from itertools import combinations
import math

from scipy.ndimage import distance_transform_edt

from .gate import SEPARATION, bubble_warning
from .merge import YIELD_PRIORITY, predict

LOOKAHEAD = 3.0  # Metres of each Nav2 plan to inspect for a crossing.
PARALLEL = math.cos(math.pi/4)
# A Nav2 goal may finish 12 cm short of its centre.
CLEARANCE = SEPARATION + .14


def segments(path):
    distance = 0.
    for p, q in zip(path, path[1:]):
        length = math.dist(p, q)
        if length < 1e-6:
            continue
        u = ((q[0]-p[0])/length, (q[1]-p[1])/length)
        yield p, u, min(length, LOOKAHEAD-distance)
        distance += length
        if distance >= LOOKAHEAD:
            break


def intersect(a, b):
    """First actual segment intersection, including bends and head-on traffic."""
    second = list(segments(b))
    for p, u, la in segments(a):
        for q, v, lb in second:
            dx, dy = q[0]-p[0], q[1]-p[1]
            if abs(dx) > la+lb or abs(dy) > la+lb or u[0]*v[0]+u[1]*v[1] > PARALLEL:
                continue
            det = u[0]*v[1]-u[1]*v[0]
            if abs(det) < 1e-6:
                # Opposite, collinear routes share more than one point.
                along = dx*u[0]+dy*u[1]
                if abs(dx*u[1]-dy*u[0]) > 1e-6 or not 0 <= along <= la+lb:
                    continue
                return predict(a, math.dist(a[0], b[0])/2), u, v
            da = (dx*v[1]-dy*v[0])/det
            db = (dx*u[1]-dy*u[0])/det
            if -1e-6 <= da <= la+1e-6 and -1e-6 <= db <= lb+1e-6:
                return (p[0]+da*u[0], p[1]+da*u[1]), u, v
    return None


def moving_together(a, b):
    return min(a['speed'], b['speed']) > .04 and math.cos(a['yaw']-b['yaw']) > PARALLEL


def remaining(xy, path):
    first = min(range(len(path)), key=lambda k: math.dist(xy, path[k]))
    return [xy, *path[first+1:]]


def rejoin(grid, xy, saved):
    """Connect to the untraversed suffix without cutting across a wall."""
    k = min(range(len(saved)), key=lambda n: math.dist(xy, saved[n]))
    join = saved[k]
    distance = math.dist(xy, join)
    if distance > 1.1 or not grid.visible(xy, join):
        return None
    steps = max(1, math.ceil(distance/.04))
    link = [predict([xy, join], distance*n/steps) for n in range(steps)]
    if any(grid.free.getpixel(grid.cell(p)) <= 200 for p in link):
        return None
    return link + saved[k:]


def passing_point(grid, clearance, robot, peers, lane, own, *, retreat=False):
    """Find a short, visible pullout clear of walls and the passing lane."""
    start = robot['xy']
    choices = []
    for degrees in range(-165, 166, 15):
        angle = robot['yaw'] + math.radians(degrees)
        dx, dy = math.cos(angle), math.sin(angle)
        # A turn toward the peer can make both local guards brake before
        # the pullout starts. Move away from a nearby rim from the first step.
        if any(math.dist(start, q) < CLEARANCE and
               (start[0]-q[0])*dx + (start[1]-q[1])*dy < .12 for q in peers):
            continue
        for step in range(1, 28 if retreat else 19):
            d = step * .05
            p = [start[0]+d*dx, start[1]+d*dy]
            col, row = grid.cell(p)
            if clearance[row, col] < .25 or any(math.dist(p, q) < min(SEPARATION, math.dist(start, q)) for q in peers):
                break
            if d < .40 or min(math.dist(p, q) for q in lane) < CLEARANCE:
                continue
            if not retreat and min(math.dist(p, q) for q in own) < .25:
                continue
            # Avoid turning back into the original lane or an unseen cell.
            if grid.visible(start, p):
                choices.append((d + abs(degrees)*.002, p))
                break
    return min(choices)[1] if choices else None


class Passing:
    def __init__(self, mission):
        self.m = mission
        self.plans = {}
        self.routes = {}
        self.meeting = None
        self.approaching = set()
        self.active = None
        self.retry_at = 0.
        self.clearing = None

    def compact_mask(self, i, j):
        pair = (min(i, j), max(i, j))
        # Do not inflate the passing robot back onto the return path as
        # soon as the original goal is restored. The normal guard is active.
        return pair in self.approaching or (pair == self.clearing and self.m.time < self.retry_at)

    def plan(self, i, poses):
        self.plans[i] = (self.m.time, [(p.pose.position.x, p.pose.position.y) for p in poses])

    def route(self, i):
        """The actual path for the current assignment, independent of replans."""
        saved = self.routes.get(i)
        r = self.m.robots[i]
        if saved and saved[0] == r['version'] and r['nav_status'] not in ('arrived', 'work_area'):
            return saved[1]
        return None

    def release(self, reason):
        if self.active:
            self.resume(reason)
        self.m.event('route_release', robots=sorted(self.routes), reason=reason)
        self.routes.clear()
        self.meeting = None
        self.approaching.clear()
        self.retry_at = self.m.time + 3.

    def temporary(self, i):
        a = self.active
        if a and a['robot'] == i and self.m.robots[i]['version'] == a['version']:
            return a['point']
        return None

    def resume(self, reason):
        a = self.active
        i = a['robot']
        r = self.m.robots[i]
        if self.temporary(i):
            r.update(version=r['version']+1, nav_status='pending')
            saved = self.routes.pop(i, None)
            if saved and reason in ('passed', 'at_goal', 'reassigned'):
                path = rejoin(self.m.grid, r['xy'], saved[1])
                if path:
                    self.routes[i] = (r['version'], path)
                    self.m.event('route_rejoin', robot=i, points=len(path))
        self.meeting = None
        self.m.event('peer_resume', robot=i, other=a['other'], reason=reason, target=r['target'])
        self.active = None
        self.approaching.clear()
        self.clearing = tuple(sorted((i, a['other']))) if reason == 'passed' else None
        self.retry_at = self.m.time + 3.

    def tick(self):
        m = self.m
        if self.active:
            a = self.active
            i, j = a['robot'], a['other']
            r, other = m.robots[i], m.robots[j]
            if not self.temporary(i) or other['version'] != a['other_version']:
                return self.resume('reassigned')
            if m.time-a['since'] > 9.:
                return self.resume('timeout')
            if m.in_work_area(r) or other['nav_status'] in ('arrived', 'work_area'):
                return self.resume('at_goal')
            # Release as soon as the other robot passes the predicted meeting
            # point. It need not reach its ultimate destination.
            if (self.past(other['xy'], a['meeting'], a['direction']) and
                    math.dist(r['xy'], other['xy']) >= SEPARATION):
                return self.resume('passed')
            return
        if m.phase != 'RUNNING':
            return
        for i in list(self.routes):
            route = self.route(i)
            if not route:
                del self.routes[i]
                continue
            # A passing robot can stop at a work site just beyond the
            # crossing. Its position is now a persistent obstacle.
            xy = m.robots[i]['xy']
            for j, peer in enumerate(m.robots):
                if i == j or math.dist(xy, peer['xy']) > 1.3:
                    continue
                if peer['nav_status'] != 'work_area' and peer['state'] not in ('working', 'gathering'):
                    continue
                if any(math.dist(q, peer['xy']) < SEPARATION for q in remaining(xy, route)):
                    del self.routes[i]
                    self.clearing = None
                    self.retry_at = m.time + 3.
                    m.event('route_release', robots=[i], reason='work_site_blocked', other=j)
                    break
        if self.meeting:
            x, y, point, directions = self.meeting
            if not self.route(x) or not self.route(y):
                self.meeting = None
                self.approaching.clear()
                return
            if any(math.dist(m.robots[i]['xy'], point) < .35 and
                   self.past(m.robots[i]['xy'], point, directions[i]) for i in (x,y)):
                self.approaching.clear()
                self.meeting = None
            elif bubble_warning(math.dist(m.robots[x]['xy'], m.robots[y]['xy'])):
                self.yield_at_crossing()
            return
        if m.time < self.retry_at:
            return
        paths = {}
        for i, r in enumerate(m.robots):
            stamp, plan = self.plans.get(i, (-math.inf, []))
            held = self.route(i)
            if not (r['ready'] and r['state'] == 'moving' and r['nav_status'] == 'navigating'
                    and r['role'] in ('survey', 'work') and r['target']
                    and math.dist(r['xy'], r['target']) > .20):
                continue
            if held:
                plan = held
            elif not plan or m.time-stamp > 1.6 or math.dist(plan[-1],r['target']) > .18:
                continue
            if min(math.dist(r['xy'], p) for p in plan) <= .30:
                paths[i] = remaining(r['xy'], plan)
        for x, y in combinations(paths, 2):
            a, b = m.robots[x], m.robots[y]
            if math.dist(a['xy'], b['xy']) > LOOKAHEAD or not m.grid.visible(a['xy'], b['xy']):
                continue
            # Co-directional at the rim: no side step. Farther away two
            # parallel headings may still turn into a real path crossing.
            if bubble_warning(math.dist(a['xy'], b['xy'])) and moving_together(a, b):
                continue
            hit = intersect(paths[x], paths[y])
            if not hit:
                continue
            point, u, v = hit
            if m.grid.free.getpixel(m.grid.cell(point)) <= 200:
                continue
            self.meeting = (x, y, point, {x:u, y:v})
            self.approaching = {(x,y)}
            for i in (x, y):
                if not self.route(i):
                    self.routes[i] = (m.robots[i]['version'], paths[i])
            m.event('route_lock', robots=[x,y], crossing=point, distance=math.dist(a['xy'],b['xy']))
            if bubble_warning(math.dist(a['xy'], b['xy'])):
                self.yield_at_crossing()
            return

    @staticmethod
    def past(xy, point, direction):
        return sum((a-b)*d for a,b,d in zip(xy, point, direction)) > .07

    def yield_at_crossing(self):
        m = self.m
        x, y, point, directions = self.meeting
        a, b = m.robots[x], m.robots[y]
        if moving_together(a, b) or not m.grid.visible(a['xy'], b['xy']):
            return
        clearance = distance_transform_edt(m.grid.pixels > 240)*m.grid.resolution
        for i in YIELD_PRIORITY:
            # The physical Nav2 goal is already in flight. Keep the avatar
            # on it and redirect only a virtual peer at outdoor crossings.
            if (i == 0 and m.cfg.get('phase2_paired')) or i not in (x, y):
                continue
            j = y if i == x else x
            r = m.robots[i]
            own = remaining(r['xy'], self.route(i))
            lane = remaining(m.robots[j]['xy'], self.route(j))
            peers = [p['xy'] for k,p in enumerate(m.robots) if k != i]
            aside = passing_point(m.grid, clearance, r, peers, lane, own)
            if not aside and j == 0 and m.cfg.get('phase2_paired'):
                # Only a virtual robot can yield to the paired lead. In a
                # bottleneck it may need to back out past the end of a wall.
                aside = passing_point(m.grid, clearance, r, peers, lane, own, retreat=True)
            if not aside:
                continue
            self.routes[i] = (r['version'], own)
            r.update(version=r['version']+1, nav_status='pending')
            self.active = dict(robot=i, other=j, point=aside, since=m.time,
                               version=r['version'], other_version=m.robots[j]['version'],
                               meeting=point, direction=directions[j])
            m.event('peer_yield', robot=i, other=j, point=aside, target=r['target'],
                    distance=math.dist(a['xy'], b['xy']))
            return
