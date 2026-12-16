"""Coordinate entry to the single-lane gate without preempting a paired goal."""
import math

from . import EXIT_ARRIVAL_RADIUS
from .gate import GATE_CENTER_X, SEPARATION, WALL_Y, warning_indices

APPROACH = (-.36, .02)
FOLLOW = (-1.20, .30)
ENTRY = (GATE_CENTER_X+.08, .85)
THROUGH = (GATE_CENTER_X, 1.45)
CLEAR = (-1.36, 2.46)
# Pull out below the lane. The LIMO can drive an arc instead of strafing.
WIDER_PULLOUTS = ((-.79, -.24), (-.96, -.22), (-1.02, -.20))
PULLOUTS = ((-1.06, .02), (-.93, -.10), (-.83, -.16))


def predict(path, distance):
    for a, b in zip(path, path[1:]):
        length = math.dist(a, b)
        if length > distance:
            return tuple(x + (y-x)*distance/length for x, y in zip(a, b))
        distance -= length
    return path[-1]


def conflict(paths, speeds, horizon=5.):
    """Compare the two intended trajectories at equal times, including stops."""
    for k in range(int(horizon*10)+1):
        a, b = (predict(p, v*k/10) for p, v in zip(paths, speeds))
        if math.dist(a, b) < SEPARATION:
            return True
    return False


def pullout(grid, start, priority_path, *, yaw=None):
    # Check the entire detour and reserve the through robot's swept path.
    length = sum(math.dist(a, b) for a, b in zip(priority_path, priority_path[1:]))
    lane = [predict(priority_path, k*.04) for k in range(math.ceil(length/.04)+1)]
    wide = ()
    if yaw is not None:
        # Prefer a larger lateral move only when it starts at a shallow angle.
        wide = tuple(p for p in WIDER_PULLOUTS
                     if abs(math.remainder(math.atan2(p[1]-start[1], p[0]-start[0])-yaw,
                                          math.tau)) <= math.radians(35))
    for p in (*wide, *PULLOUTS):
        path = grid.path(start, p)
        if not path or math.dist(path[-1], p) > .06:
            continue
        if not grid.visible(start, p):
            continue
        length_to_side = math.dist(start, p)
        segment = [predict([start, p], k*.04)
                   for k in range(math.ceil(length_to_side/.04)+1)]
        if p in wide and any(grid.free.getpixel(grid.cell(q)) <= 200 for q in segment[1:]):
            continue
        if any(math.dist(q, priority_path[0]) < SEPARATION for q in segment):
            continue
        if min(math.dist(p, s) for s in lane) >= SEPARATION + EXIT_ARRIVAL_RADIUS:
            return list(p)
    return None


class GatePassage:
    """Give each robot its own route, releasing it to PPO on its own exit."""
    def __init__(self, mission):
        self.m = mission
        self.phase = 'approach'
        n = len(mission.robots)
        self.since = [mission.time]*n
        self.warning = False
        self.side = None
        self.routes = [[list(p) for p in route] for route in (
            (APPROACH, FOLLOW, THROUGH, (-.78, WALL_Y+.48)),
            (ENTRY, THROUGH, CLEAR))]
        if n == 3:
            # Let 3 leave its corner while 2 moves along the lower wall.
            self.routes[1][:1] = [[-.56, .71], list(ENTRY)]
            self.routes.append([list(ENTRY), list(THROUGH), [-1.59, 2.9]])
        self.steps = [0]*n
        self.cleared = [False]*n
        self.problems = ['']*n
        self.follow_goals = [None]*n

    @property
    def blocker(self):
        return ' '.join(filter(None, self.problems))

    def remaining(self, i):
        return self.routes[i][self.steps[i]:]

    def start_problem(self):
        for i, r in enumerate(self.m.robots):
            p = self.routes[i][0]
            if not math.isfinite(self.m.grid.distance(r['xy'], p)):
                return f'리모{i+1} 합류 접근점 {p}까지 관측된 경로가 없습니다. 출발 자세와 스캔을 확인하세요.'
        return ''

    def follow_target(self, p):
        """If the bend is occupied, keep moving along the outside of the turn."""
        m = self.m
        first, second = m.robots[:2]
        if self.cleared[1] or tuple(p) not in (FOLLOW, THROUGH):
            return p
        if not second['ready']:
            return None
        other = [second['xy'], *self.remaining(1)]
        speed = m.cfg['speed_mps']
        paths = [[first['xy'], p], other]
        risk = conflict(paths, (.22 if m.cfg.get('phase2_paired') else speed, speed))
        # Keep the next goal clear even if robot 2 pauses to turn.
        if not risk and math.dist(second['xy'], p) >= SEPARATION + EXIT_ARRIVAL_RADIUS:
            return p
        if tuple(p) == FOLLOW and self.side is None:
            self.side = pullout(m.grid, first['xy'], other,
                                    yaw=None if m.pair else first['yaw'])
            if self.side:
                self.routes[0].insert(self.steps[0], self.side)
                return self.side
        return None

    def open_segment(self, i, target):
        """Pick the furthest reachable point before the next robot."""
        m = self.m
        start = m.robots[i]['xy']
        peers = [r['xy'] for j, r in enumerate(m.robots) if i != j and r['ready']]
        margin = EXIT_ARRIVAL_RADIUS if m.pair else .08
        clearance = SEPARATION + margin
        best = None
        for point in m.grid.path(start, target):
            if point == start or point == target:
                continue
            if any(math.dist(point, peer) < clearance for peer in peers):
                break
            if (math.dist(start, point) >= .22 and m.grid.visible(start, point)
                    and m.grid.free.getpixel(m.grid.cell(point)) > 200):
                best = point
        return best

    def advance(self, i):
        m = self.m
        r = m.robots[i]
        if self.cleared[i] or not r['ready'] or m.waiting_for_pair(r):
            return
        self.problems[i] = ''
        p = self.routes[i][self.steps[i]]
        temporary = self.follow_goals[i]
        active = p if temporary is None else temporary
        if r['target'] == active:
            if r['nav_status'] != 'arrived' or r['speed'] >= .045:
                return
            if temporary is None and math.dist(r["xy"], active) > EXIT_ARRIVAL_RADIUS:
                self.problems[i] = f'리모{i+1} 경유지 도착 오차 초과'
                return
            self.since[i] = m.time
            self.follow_goals[i] = None
            if temporary is None:
                self.steps[i] += 1
                if not self.remaining(i):
                    m.assign(i, 'idle')
                    self.cleared[i] = True
                    m.event('room_exited', robot=i, xy=list(r['xy']))
                    return
                p = self.routes[i][self.steps[i]]
        goal = self.follow_target(p) if i == 0 else p
        if goal is None or (self.steps[i] and any(j != i and peer['ready'] and
                               math.dist(peer['xy'], goal) < SEPARATION + EXIT_ARRIVAL_RADIUS
                               for j, peer in enumerate(m.robots))):
            goal = self.open_segment(i, p)
            if goal is None:
                m.assign(i, "idle")
                self.problems[i] = f'리모{i+1} 앞차가 비울 공간 확인'
                return
            if goal != self.routes[i][self.steps[i]]:
                self.follow_goals[i] = goal
                m.event('gate_follow', robot=i, target=goal)
        p = goal
        if not math.isfinite(m.grid.distance(r['xy'], p)):
            self.problems[i] = f'리모{i+1} {p}까지 관측된 경로 대기'
            return
        m.assign(i, 'survey', p)

    def tick(self):
        m = self.m
        positions = [r['xy'] for r in m.robots]
        warning = warning_indices(positions)
        if warning and not self.warning:
            m.event('bubble_warning', robots=sorted(warning),
                    distance=min(math.dist(positions[i], positions[j])
                                 for i in warning for j in warning if i < j))
        self.warning = bool(warning)
        if self.phase in ('done', 'blocked'):
            return self.phase == 'done'
        for i in reversed(range(len(m.robots))):
            if not self.cleared[i] and m.time - self.since[i] > 75:
                self.problems[i] = f'리모{i+1} 합류 경유지 시간 초과 {self.problems[i]}'
                self.phase = 'blocked'
                m.event('gate', stage=self.phase, robot=i, reason=self.blocker)
                return False
            self.advance(i)
        if all(self.cleared):
            stage = 'done'
        elif self.cleared[0]:
            stage = 'pass'
        elif self.side and self.m.robots[0]['target'] == self.side:
            stage = 'yield'
        else:
            stage = 'resume' if self.steps[0] else 'approach'
        if stage != self.phase:
            self.phase = stage
            m.event('gate', stage=stage, yield_xy=self.side)
        return any(self.cleared)

    def status(self):
        return dict(stage=self.phase, warning=self.warning, yield_xy=self.side,
                    blocker=self.blocker, cleared=list(self.cleared), steps=list(self.steps))
