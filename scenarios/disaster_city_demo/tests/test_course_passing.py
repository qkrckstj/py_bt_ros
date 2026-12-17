"""Replay outdoor crossings without ROS or a running simulator."""
import math
import numpy as np
import pytest
from PIL import Image

from disaster_city.engine import Mission
from disaster_city.work_course.gate import SEPARATION
from disaster_city.work_course.passing import Passing, intersect


class Floor:
    def __init__(self):
        self.resolution = .05
        self.pixels = np.full((121, 121), 254, dtype=np.uint8)
        self.pixels[[0, -1], :] = self.pixels[:, [0, -1]] = 0
        self.free = Image.fromarray(self.pixels)

    def cell(self, xy):
        return tuple(round(v/self.resolution)+60 for v in xy)

    def visible(self, a, b):
        return True


@pytest.fixture
def encounter():
    m = Mission(dict(starts=[[-.53, 0], [-2, 2], [0, -.53]], initial_battery=[100]*3,
                     speed_mps=.18), Floor())
    m.phase = 'RUNNING'
    passing = Passing(m)
    for i, target, yaw in [(0, [1.3, 0], 0.), (2, [0, 1.3], math.pi/2)]:
        r = m.robots[i]
        m.pose(i, r['xy'], yaw, .18)
        m.assign(i, 'survey', target)
        r.update(state='moving', nav_status='navigating')
        passing.plans[i] = (0., np.linspace(r['xy'], target, 41).tolist())
    return m, passing


def test_yield_only_redirects_nav_then_releases_before_peer_arrives(encounter):
    m, p = encounter
    r = m.robots[2]
    r.update(role='work', task='3', slot=1)
    p.tick()
    point = p.temporary(2)
    assert point and not p.temporary(0)
    assert min(math.dist(point, q) for q in p.plans[0][1]) >= SEPARATION
    assert (r['role'], r['task'], r['slot'], r['target']) == ('work', '3', 1, [0, 1.3])
    version = r['version']
    m.pose(2, point, 0., 0.)
    r['nav_status'] = 'aside'
    m.pose(0, [-.25, 0], 0., .18)
    p.tick()
    assert p.temporary(2) and r['version'] == version
    m.pose(0, [.25, 0], 0., .18)
    p.tick()
    assert p.active is None and r['version'] == version+1
    assert r['target'] == [0, 1.3] and r['nav_status'] == 'pending'
    assert m.events[-1]['reason'] == 'passed'
    assert p.route(2)[-5:] == p.plans[2][1][-5:]
    assert p.route(0)[-1] == [1.3, 0]
    assert not p.approaching and p.compact_mask(2, 0) and not p.compact_mask(1, 0)
    m.time += 3.
    assert not p.compact_mask(0, 2)


@pytest.mark.parametrize('case', ['wall', 'working', 'stale', 'changed', 'separated'])
def test_no_pullout_if_no_safe_conflict(encounter, case):
    m, p = encounter
    if case == 'wall':
        m.grid.pixels[:] = 205
    if case == 'working':
        m.robots[2]['state'] = 'working'
    if case == 'stale':
        m.time = 2.
    if case == 'changed':
        m.robots[0]['target'] = [-1., 1.]
    if case == 'separated':
        m.grid.visible = lambda a, b: False
    p.tick()
    assert p.active is None


def test_reassignment_supersedes_temporary_goal(encounter):
    m, p = encounter
    p.tick()
    assert p.temporary(2)
    m.assign(2, 'work', [1., 1.], '3', 1)
    version = m.robots[2]['version']
    p.tick()
    assert p.active is None and m.robots[2]['target'] == [1., 1.]
    assert m.robots[2]['version'] == version


def test_stalled_or_failed_pass_does_not_drop_task(encounter):
    m, p = encounter
    p.tick()
    m.time = 10.
    p.tick()
    assert p.active is None and m.events[-1]['reason'] == 'timeout'
    assert m.robots[2]['target'] == [0, 1.3]


def test_parallel_or_truncated_tracks_do_not_trigger():
    def track(start, end):
        return np.linspace(start, end, 25).tolist()
    a = track([-.1, 0], [1., 0])
    assert not intersect(a, track([-.6, 0], [1., 0]))
    assert not intersect(a, track([0, -1.5], [0, -.42]))
    assert intersect(a, track([1., 0], [-1., 0]))


@pytest.mark.parametrize('blocked', [False, True])
def test_bent_paths_require_an_observed_intersection(encounter, blocked):
    m, p = encounter
    # Both Nav2 plans initially turn away from a shared intersection.
    p.plans[0] = (0., [[-.53, 0], [-.53, .75], [1.3, 0]])
    p.plans[2] = (0., [[0, -.53], [.75, -.53], [0, 1.3]])
    if blocked:
        m.grid.free = Image.new('L', m.grid.free.size, 0)
    p.tick()
    assert bool(p.active) == (not blocked)


def test_failed_nav2_pullout_restores_survey_without_retry_loop(encounter):
    m, p = encounter
    p.tick()
    p.resume('unreachable')
    assert m.robots[2]['role'] == 'survey' and m.robots[2]['target'] == [0, 1.3]
    m.robots[2]['nav_status'] = 'navigating'
    p.tick()
    assert not p.active


@pytest.mark.parametrize('distance', [.76, .761, .91, 1.05])
def test_only_the_red_pair_can_yield(encounter, distance):
    from disaster_city.work_course.gate import bubble_warning
    m, p = encounter
    # A third robot can be red with blue without authorizing yellow to move.
    m.pose(1, [-1.1, .04], 0., 0.)
    for i, start, target in [(0, [-.50, 0.], [1., 0.]),
                              (2, [0., -math.sqrt(distance**2-.50**2)], [0., 1.])]:
        r = m.robots[i]
        m.pose(i, start, r['yaw'], .18)
        r['target'] = target
        p.plans[i] = (0., np.linspace(start, target, 41).tolist())
    versions = [r['version'] for r in m.robots]
    p.tick()
    assert bool(p.active) == bubble_warning(distance)
    if not p.active:
        assert [r['version'] for r in m.robots] == versions
        assert not any(e['kind'] == 'peer_yield' for e in m.events)


def test_same_direction_and_near_misses_are_not_crossings():
    def track(start, end):
        return np.linspace(start, end, 25).tolist()
    east = track([0., 0.], [1., 0.])
    assert not intersect(east, track([.02, .73], [1., .15]))
    assert not intersect(east, track([.50, .34], [.50, .04]))
    assert not intersect(east, track([.56, .43], [-.50, .43]))
    assert not intersect(east, track([.62, .02], [1., .02]))


def test_crossing_guard_preserves_wall_body_and_third_robot_checks():
    from disaster_city.peer_avoidance import filter_command
    robots = [dict(xy=[0.,0.], yaw=0.), dict(xy=[.9, 0.], yaw=math.pi)]
    def command(free=lambda x,y: True):
        return filter_command(0, robots, .18, 0., free, SEPARATION, smooth=True, crossing_with={1})
    assert command()[0] > 0
    assert command(lambda x,y: x < .02)[0] == 0
    robots[1]['xy'] = [.73, 0.]
    assert command()[0] * .2 <= .01
    robots[1]['xy'] = [.44, 0.]
    assert command()[0] == 0
    robots[1]['xy'] = [.90, 0.]
    robots.append(dict(xy=[.73, 0.], yaw=0.))
    assert command()[0] == 0


def test_curved_near_miss_does_not_cross_the_other_lane():
    # The endpoints' chord crosses, but the actual path stays above the lane.
    a = [(-.5, 0.), (-.3, .45), (.1, .45), (.5, 0.)]
    b = [(0., -.5), (0., -.1), (0., .1), (0., .35)]
    assert not intersect(a, b)


def test_co_directional_motion_does_not_trigger_on_a_later_bend(encounter):
    m, p = encounter
    m.robots[2]['yaw'] = .1
    p.tick()
    assert not p.active and not p.approaching


def test_pullout_increases_the_gap_immediately(encounter):
    m, p = encounter
    p.tick()
    assert p.active
    r = m.robots[p.active['robot']]
    other = m.robots[p.active['other']]['xy']
    first_step = [a + .05*(b-a) for a,b in zip(r['xy'], p.active['point'])]
    assert math.dist(first_step, other) > math.dist(r['xy'], other)


def test_keep_initial_curved_plan_when_nav2_replans(encounter):
    m, p = encounter
    # Both initially face north. Blue bends around the right, then crosses
    # yellow's line to reach a goal to the left, as in the RViz example.
    blue = [[.50, -1.5], [.85, -.60], [.80, -.15], [.50, .22], [-.4, .22]]
    yellow = [[0., -.35], [0., .05], [0., 1.]]
    for i, path in [(0, blue), (2, yellow)]:
        m.pose(i, path[0], math.pi/2, .18)
        m.robots[i]['target'] = path[-1]
        p.plans[i] = (m.time, path)
    p.tick()
    assert p.approaching == {(0, 2)} and not p.active
    assert p.route(0) == blue and p.route(2) == yellow
    p.plans[0] = (m.time, [blue[0], [1.5, -1.], blue[-1]])
    m.time += 2.
    p.tick()
    assert p.route(0) == blue and not p.active
    assert not p.route(1)
    m.pose(0, [.5, .22], math.pi, .18)
    m.pose(2, [0., -.29], math.pi/2, .18)
    p.tick()
    assert p.temporary(2) and p.route(0) == blue
    assert not p.route(2)
    m.pose(2, p.temporary(2), 0., 0.)
    m.pose(0, [-.17, .22], math.pi, .18)
    p.tick()
    assert not p.active and p.route(2)[-2:] == yellow[-2:]


def test_locked_paths_follow_assignment_lifetime(encounter):
    m, p = encounter
    m.pose(0, [-.75, 0.], 0., .18)
    p.tick()
    assert p.route(0) and p.route(2) and not p.active
    m.assign(2, 'survey', [1., -1.])
    assert p.route(2) is None
    p.tick()
    assert not p.approaching and p.route(0)
    m.robots[0]['nav_status'] = 'arrived'
    assert p.route(0) is None
    p.tick()
    assert not p.routes


def test_blocked_rejoin_returns_to_planner(encounter):
    m, p = encounter
    p.tick()
    m.pose(2, p.temporary(2), 0., 0.)
    m.pose(0, [.25, 0.], 0., .18)
    m.grid.visible = lambda a, b: False
    p.tick()
    assert not p.active and not p.route(2)
    assert m.robots[2]['target'] == [0., 1.3]
    assert m.robots[2]['nav_status'] == 'pending'


def test_controller_failure_restores_navigation_without_dropping_tasks(encounter):
    m, p = encounter
    p.tick()
    p.release('path_blocked')
    assert not p.active and not p.routes and not p.approaching
    assert m.robots[0]['target'] == [1.3, 0.] and m.robots[2]['target'] == [0., 1.3]
    p.tick()
    assert not p.routes


@pytest.mark.parametrize('offset,blocked', [(.24, True), (.85, False)])
def test_only_replan_when_work_site_blocks_remaining_route(encounter, offset, blocked):
    m, p = encounter
    p.tick()
    m.pose(2, p.temporary(2), 0., 0.)
    m.pose(0, [offset, 0.], 0., 0.)
    p.tick()
    assert p.route(2)
    m.robots[0].update(state='working', nav_status='work_area')
    p.tick()
    assert bool(p.route(2)) != blocked
    if blocked:
        assert m.events[-1]['reason'] == 'work_site_blocked'
    assert m.robots[2]['target'] == [0., 1.3]


@pytest.mark.parametrize('peer', [1, 2])
def test_paired3_preserves_inflight_real_goal_and_yields_virtual_peer(encounter, peer):
    m, p = encounter
    m.cfg['phase2_paired'] = True
    if peer == 1:
        m.robots[1], m.robots[2] = m.robots[2], m.robots[1]
        m.robots[1]['id'], m.robots[2]['id'] = 1, 2
        p.plans[1] = p.plans.pop(2)
    blue = m.robots[0]
    version, target = blue['version'], blue['target']
    p.tick()
    assert p.temporary(peer) and not p.temporary(0)
    assert p.route(0)[-1] == target and blue['version'] == version
    p.release('path_blocked')
    assert not p.route(0) and blue['version'] == version and blue['target'] == target
