"""Coordinate entry to the single-lane gate without preempting a paired goal."""
import math

from . import EXIT_ARRIVAL_RADIUS
from .gate import GATE_CENTER_X, SEPARATION, WALL_Y, three_robot_course, warning_indices

APPROACH = (-.36, .02)
FOLLOW = (-1.20, .30)
ENTRY = (GATE_CENTER_X+.08, .85)
THROUGH = (GATE_CENTER_X, 1.45)
CLEAR = (-1.36, 2.46)
# Pull out below the lane. The LIMO can drive an arc instead of strafing.
WIDER_PULLOUTS = ((-.79, -.24), (-.72, -.22))
PULLOUTS = ((-.83, -.16), (-.93, -.10))
YIELD_PRIORITY = (2, 0, 1)  # Yellow, blue, pink.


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


def pullout(grid, start, priority_path, *, yaw=None, candidates=None):
    # Check the entire detour and reserve the through robot's swept path.
    length = sum(math.dist(a, b) for a, b in zip(priority_path, priority_path[1:]))
    lane = [predict(priority_path, k*.04) for k in range(math.ceil(length/.04)+1)]
    wide = ()
    if yaw is not None:
        # Prefer a larger lateral move only when it starts at a shallow angle.
        wide = tuple(p for p in WIDER_PULLOUTS
                     if abs(math.remainder(math.atan2(p[1]-start[1], p[0]-start[0])-yaw,
                                          math.tau)) <= math.radians(35))
    for p in (*wide, *PULLOUTS) if candidates is None else candidates:
        path = grid.path(start, p)
        if math.dist(start, p) < .22 or not path or math.dist(path[-1], p) > .06:
            continue
        if not grid.visible(start, p):
            continue
        length_to_side = math.dist(start, p)
        segment = [predict([start, p], k*.04)
                   for k in range(math.ceil(length_to_side/.04)+1)]
        if (p in wide or candidates is not None) and any(grid.free.getpixel(grid.cell(q)) <= 200 for q in segment[1:]):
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
        self.yielding = None
        self.yielded = set()
        self.routes = [[list(p) for p in route] for route in (
            (APPROACH, FOLLOW, THROUGH, (-.78, WALL_Y+.48)),
            (ENTRY, THROUGH, CLEAR))]
        if n == 3:
            # Let 3 leave its corner while 2 moves along the lower wall.
            self.routes[1][:1] = [[-.56, .71], list(ENTRY)]
            self.routes.append([list(ENTRY), list(THROUGH), [-1.59, 2.9]])
        if three_robot_course(mission.cfg):
            # The diagonal from FOLLOW cuts the inner corner. Align the lead
            # on the same entry line as both other robots before crossing.
            self.routes[0].insert(2, list(ENTRY))
            if (mission.cfg.get('phase2_paired')
                    and math.dist(mission.cfg['starts'][0], APPROACH) <= EXIT_ARRIVAL_RADIUS):
                # Match the first leg checked by the receiver during preparation.
                self.routes[0].pop(0)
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

    def yield_point(self, i, other):
        robot = self.m.robots[i]
        x, y = robot['xy']
        candidates = None
        if i != 0:
            yaw = robot['yaw']
            candidates = [
                (x + length*math.cos(yaw + math.radians(turn)),
                 y + length*math.sin(yaw + math.radians(turn)))
                for turn in (25, -25, 35, -35) for length in (.42, .30)
            ]
            candidates = [p for p in candidates if p[1] < WALL_Y-.18]
        return pullout(self.m.grid, robot['xy'], other,
                       yaw=None if self.m.pair and not three_robot_course(self.m.cfg) else robot['yaw'], candidates=candidates)

    def choose_yield(self, i, peer_id):
        """Prefer yellow, then blue, then pink among robots able to pull aside."""
        m = self.m
        clearance = SEPARATION + EXIT_ARRIVAL_RADIUS
        if self.yielding is not None:
            return None
        for candidate in YIELD_PRIORITY:
            if candidate not in (i, peer_id) or candidate in self.yielded:
                continue
            robot = m.robots[candidate]
            if (not robot['ready'] or robot['xy'][1] >= WALL_Y-.18
                    or (candidate != i and robot['target'] is not None)
                    or m.waiting_for_pair(robot)):
                continue
            priority = peer_id if candidate == i else i
            other = [m.robots[priority]['xy'], *self.remaining(priority)]
            p = self.yield_point(candidate, other)
            if p is None:
                continue
            move = [robot['xy'], p]
            end_distance = math.dist(*move)
            others = [r['xy'] for j, r in enumerate(m.robots) if j != candidate and r['ready']]
            if any(math.dist(p, xy) < clearance or any(
                    math.dist(predict(move, k*.04), xy) < SEPARATION
                    for k in range(math.ceil(end_distance/.04)+1)) for xy in others):
                continue
            self.side, self.yielding = p, candidate
            self.yielded.add(candidate)
            self.routes[candidate].insert(self.steps[candidate], p)
            m.event('gate_yield', robot=candidate, other=priority, target=p)
            if candidate == i:
                return p
            m.assign(candidate, 'survey', p)
            return None
        return None

    def follow_target(self, i, p):
        m = self.m
        robot = m.robots[i]
        speed = m.cfg['speed_mps']
        pace = .22 if i == 0 and m.cfg.get('phase2_paired') else speed
        for j, peer in enumerate(m.robots):
            if j == i or not peer['ready'] or self.cleared[j]:
                continue
            # Use path prediction near the merge. Once a robot is in the
            # narrow lane, a free forward segment is its only alternative.
            priority_path = [peer['xy'], peer['target']] if peer['target'] else [peer['xy']]
            overlaps = math.dist(peer['xy'], p) < SEPARATION + EXIT_ARRIVAL_RADIUS
            approaching = robot['xy'][1] < WALL_Y-.18
            risk = approaching and conflict([[robot['xy'], p], priority_path], (pace, speed))
            if overlaps or risk:
                # If a peer is already leaving this lane, use the free part
                # of the approach before considering another pull-out.
                if (self.first_approach(i, p) and peer['target'] and peer['speed'] > .045
                        and math.dist(peer['target'], p) > math.dist(peer['xy'], p)):
                    segment = self.open_segment(i, p)
                    if segment is not None:
                        return segment
                return self.choose_yield(i, j) if approaching else None
        return p

    def first_approach(self, i, target):
        m = self.m
        return (i == 0 and three_robot_course(m.cfg)
                and self.steps[i] == 1 and i not in self.yielded and tuple(target) == FOLLOW
                and m.robots[i]['xy'][0] > APPROACH[0]-.15)

    def open_segment(self, i, target):
        """Pick the furthest reachable point before the next robot."""
        m = self.m
        start = m.robots[i]['xy']
        peers = [r['xy'] for j, r in enumerate(m.robots) if i != j and r['ready']]
        margin = EXIT_ARRIVAL_RADIUS if m.pair and (i == 0 or not three_robot_course(m.cfg)) else .08
        clearance = SEPARATION + margin
        best = None
        # If the far side is still occupied, end a short follow goal before
        # the opening. Never ask Nav2 to brake halfway through the doorway.
        entering = three_robot_course(m.cfg) and tuple(target) == THROUGH
        aligning = three_robot_course(m.cfg) and tuple(target) == ENTRY
        approach = self.first_approach(i, target)
        path = m.grid.path(start, target)
        if i == 0 and self.steps[i] > 0:
            # A grid path can initially skirt the bottom wall. After yielding,
            # use the direct corridor to the next waypoint for short advances.
            # Do not turn into the corner for a temporary goal.
            if not path:
                return None
            length = math.dist(start, target)
            path = [list(predict([start, target], k*.04))
                    for k in range(1, math.ceil(length/.04))]
        for point in path:
            if entering and point[1] > ENTRY[1]:
                break
            # Leave enough room to turn onto the entry line in a single arc.
            if aligning and math.dist(point, ENTRY) < 2 * EXIT_ARRIVAL_RADIUS:
                break
            if point == start or point == target:
                continue
            if any(math.dist(point, peer) < clearance for peer in peers):
                break
            free = m.grid.free.getpixel(m.grid.cell(point)) > 200
            if i == 0 and self.steps[i] > 0:
                if not free or not m.grid.visible(start, point):
                    break
                if point[1] < .19 and not approach:
                    continue
                if approach:
                    speed = m.cfg['speed_mps']
                    if any(conflict([[start, point], [r['xy'], r['target']]], (speed, speed))
                           for j, r in enumerate(m.robots) if j != i and r['ready'] and r['target']):
                        break
            if (math.dist(start, point) >= .22 and free and m.grid.visible(start, point)):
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
        # A cancelled follow goal must not mask arrival at the next waypoint.
        if temporary is not None and r['target'] != temporary and three_robot_course(m.cfg):
            self.follow_goals[i] = temporary = None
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
                if self.yielding == i and p == self.side:
                    self.yielding = None
                self.steps[i] += 1
                if not self.remaining(i):
                    m.assign(i, 'idle')
                    self.cleared[i] = True
                    m.event('room_exited', robot=i, xy=list(r['xy']))
                    return
                p = self.routes[i][self.steps[i]]
        goal = self.follow_target(i, p) if self.steps[i] else p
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
        elif self.yielding is not None:
            stage = 'yield'
        else:
            stage = 'resume' if self.steps[0] else 'approach'
        if stage != self.phase:
            self.phase = stage
            m.event('gate', stage=stage, yield_xy=self.side)
        return any(self.cleared)

    def status(self):
        return dict(stage=self.phase, warning=self.warning, yield_xy=self.side,
                    yielding=self.yielding, blocker=self.blocker, cleared=list(self.cleared), steps=list(self.steps))
