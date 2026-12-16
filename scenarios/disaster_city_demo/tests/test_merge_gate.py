"""Single-lane phase 2, offline with no active ROS graph or SSH."""
import math
from types import SimpleNamespace

import numpy as np
import pytest
from PIL import Image

from disaster_city.engine import Mission
from disaster_city.work_course import gate
from disaster_city.work_course.mapping import CourseMap
from disaster_city.work_course.merge import APPROACH, CLEAR, ENTRY, FOLLOW, THROUGH, GatePassage, conflict
from disaster_city.work_course.paired import Pair
from disaster_city.work_course.profile import ASSETS, build


def test_sim_wall_and_installed_map(tmp_path):
    cfg = build(tmp_path, phase2=True, merge=True)
    assert cfg['starts'] == [list(gate.LEAD_START), list(gate.SECOND_START)]
    g = CourseMap(tmp_path/'city.pgm')
    truth = np.array(Image.open(tmp_path/'course_layout.pgm'))
    mask = gate.wall_cells(g.x, g.y)
    assert np.all(truth[mask] == 0) and np.all(g.pixels[mask & ~g.room] == 205)
    assert 'DEF MERGE_WALL' in (tmp_path/'city.wbt').read_text()
    # Blocking the opening must disconnect the outside from the start.
    from scipy.ndimage import label
    free = truth > 240
    start, end = [g.cell(p)[::-1] for p in (gate.LEAD_START, THROUGH)]
    cc, _ = label(free)
    assert cc[start] == cc[end] != 0
    free[(g.x < gate.WALL_LEFT) & (abs(g.y-gate.WALL_Y)<.06)] = False
    cc, _ = label(free)
    assert cc[start] != cc[end]
    source = ASSETS/'map.yaml'
    gate.room_reference(source, tmp_path/'room')
    copy = np.asarray(Image.open(tmp_path/'room/gate.pgm'))
    original = np.asarray(Image.open(ASSETS/'map.pgm'))
    assert np.all(copy[mask] == 0) and np.array_equal(copy[~mask], original[~mask])


@pytest.mark.parametrize('pose', [(1.45,.54,-2.35), (.5,.04,0.), (.2,.17,math.pi)])
def test_unsafe_start_rejected(tmp_path, pose):
    with pytest.raises(ValueError):
        build(tmp_path, phase2=True, merge=True, prepared_pose=pose)


def test_prediction_checks_convergence_and_timing():
    paths = [[p, ENTRY, THROUGH] for p in (APPROACH, (-.74,.74))]
    assert conflict(paths, (.22,.18))
    assert not conflict(paths, (.22,.18), horizon=.2)
    assert not conflict([[(0,0),(2,0)],[(0,.8),(2,.8)]], (.2,.2))


@pytest.fixture
def fleet(tmp_path):
    pose = (.45,.03,math.pi)
    cfg = build(tmp_path, phase2=True, merge=True, prepared_pose=pose)
    assert cfg['phase2_paired'] and cfg['starts'][0] == list(pose[:2])
    # Use a fully observed test fixture to isolate coordination from mapping.
    (tmp_path/'city.pgm').write_bytes((tmp_path/'course_layout.pgm').read_bytes())
    m = Mission(cfg, CourseMap(tmp_path/'city.pgm'))
    m.phase = 'RUNNING'
    m.pair = Pair.__new__(Pair)
    m.pair.fault = ''
    m.pair.state = 'arrived'
    for i, p in enumerate(cfg['starts']):
        m.pose(i, p, math.pi, 0.)
    plan = GatePassage(m)
    plan.tick()
    assert m.robots[0]['target'] == list(APPROACH)
    assert m.robots[1]['target'] == list(ENTRY)
    m.pair.version = m.robots[0]['version']
    return m, plan


def arrive(m, plan, i):
    r = m.robots[i]
    assert r['target'] is not None
    m.pose(i, r['target'], math.pi, 0.)
    r['nav_status'] = 'arrived'
    if i == 0:
        m.pair.version = r['version']
    plan.tick()


def test_purple_never_waits_for_physical_arrival(fleet):
    from disaster_city.work_course.search import Search
    m, plan = fleet
    a, b = m.robots
    m.pair.state = 'moving'
    arrive(m, plan, 0)
    assert a['target'] == list(APPROACH)
    for target in (ENTRY, THROUGH, CLEAR):
        assert b['target'] == list(target)
        arrive(m, plan, 1)
    assert plan.cleared == [False, True]
    search = Search(m)
    search.gate = plan
    m.discover(2, 'simulated_scan_coverage', 1)
    search.tree.tick()
    assert b['target'] and b['role'] == 'survey'
    assert a['target'] == list(APPROACH)
    version = b['version']
    plan.tick()
    assert b['version'] == version and b['target']
    m.pair.state = 'arrived'
    plan.tick()
    assert a['target'] == list(FOLLOW) and plan.side is None
    for _ in range(3):
        arrive(m, plan, 0)
    assert plan.phase == 'done' and all(plan.cleared)


def test_yield_and_follow_before_leader_arrives(fleet):
    m, plan = fleet
    a,b = m.robots
    m.pose(1, [-.95,.72], math.pi, .15)
    arrive(m, plan, 0)
    assert plan.side and a['target'] == plan.side and not plan.warning
    assert b['target'] == list(ENTRY)
    arrive(m, plan, 1)
    assert b['target'] == list(THROUGH)
    m.pose(1, [-1.34,1.22], math.pi/2, .15)
    m.pose(0, plan.side, math.pi, 0.)
    a['nav_status'] = 'arrived'
    plan.tick()
    assert a['target'] == plan.side  # stale physical acknowledgement
    m.pair.version = a['version']
    plan.tick()
    assert a['target'] == list(FOLLOW) and b['target'] == list(THROUGH)
    assert not any(plan.cleared)


def test_no_yield_space_blocks_only_follower(fleet, monkeypatch):
    m, plan = fleet
    monkeypatch.setattr(m.grid,'path',lambda a,b: [])
    m.pose(1, [-1.1,.66], math.pi, .15)
    arrive(m, plan, 0)
    assert not m.robots[0]['target'] and plan.blocker
    assert m.robots[1]['target'] == list(ENTRY)
    arrive(m, plan, 1)
    assert m.robots[1]['target'] == list(THROUGH)
    m.time = 76.
    plan.tick()
    assert plan.phase == 'blocked'


@pytest.mark.parametrize('failed', [True, False])
def test_robot_checks_each_gate_goal_before_dispatch(failed):
    pytest.importorskip('nav2_msgs')
    from disaster_city.work_course.paired_robot import Receiver
    r = Receiver.__new__(Receiver)
    r.version = None
    r.state = 'ready'
    r.pose = (.45,.03,math.pi)
    r.problem = ''
    r.health = lambda now: ''
    r.poll_action = r.log_progress = lambda now: None
    log = []
    r.send_goal = lambda now: log.append('sent')
    r.stop = lambda reason: log.append(reason)
    r.plan = SimpleNamespace(capture=lambda pose,target: log.append(target), check=lambda *args: None,
                             pose_problem=lambda pose: '', checked=False, failure='')
    goal = [*APPROACH,math.pi]
    r.update(dict(goal=goal, version=1, doorway=True), .1)
    assert log == [goal[:2]] and r.state == 'checking'
    r.plan.checked = not failed
    r.plan.failure = 'blocked' if failed else ''
    r.update({}, .2)
    assert log == [goal[:2], 'blocked' if failed else 'sent']


def test_first_paired_goal_matches_preparation(fleet):
    from disaster_city.work_course.search import Search
    m,plan = fleet
    search = Search(m)
    assert search.next_exit_waypoint(0, gate.LEAD_START) == list(APPROACH)
    assert not plan.start_problem()
    m.grid.distance = lambda a,b: math.inf
    assert '리모1' in plan.start_problem()


def test_visible_warning_uses_rims_even_when_prediction_is_early():
    assert not gate.bubble_warning(.876)
    assert not gate.bubble_warning(2*gate.BUBBLE + .05)
    assert gate.bubble_warning(2*gate.BUBBLE + .04)
    assert gate.bubble_warning(2*gate.BUBBLE)


def test_three_sim_robots_start_and_release_independently(tmp_path):
    from disaster_city.work_course.search import Search
    cfg = build(tmp_path, phase2=True, merge=True, third=True)
    assert not cfg.get('phase2_paired')
    assert cfg['starts'][2] == list(gate.THIRD_START)
    assert len(cfg['initial_battery']) == len(cfg['start_yaws']) == 3
    (tmp_path/'city.pgm').write_bytes((tmp_path/'course_layout.pgm').read_bytes())
    m = Mission(cfg, CourseMap(tmp_path/'city.pgm'))
    m.phase = 'RUNNING'
    for i,p in enumerate(cfg['starts']):
        m.pose(i,p,cfg['start_yaws'][i],0.)
    search = Search(m)
    search.tree.tick()
    assert all(r['target'] for r in m.robots)
    assert not search.gate.warning
    assert search.gate.routes[2][1][1] > gate.WALL_Y
    before = [r['version'] for r in m.robots[:2]]
    for _ in search.gate.routes[2]:
        arrive(m,search.gate,2)
    search.tree.tick()
    assert search.gate.cleared == [False,False,True]
    assert [r['version'] for r in m.robots[:2]] == before
    assert m.robots[2]['target'] and m.robots[2]["role"] in ("survey", "work")
    assert not m.robots[2]['target'] in search.gate.remaining(0)


def test_third_robot_is_sim_only(tmp_path):
    with pytest.raises(ValueError):
        build(tmp_path, phase2=True, merge=True, third=True, prepared_pose=(*gate.LEAD_START, math.pi))


def test_only_close_pair_lights_up():
    assert gate.warning_indices([(0.,0.),(1.,1.),(.67,0.)]) == {0,2}
    assert not gate.warning_indices([(0.,0.),(1.,1.),(.80,0.)])


def test_convoy_advances_into_free_segment_while_entry_is_occupied(tmp_path):
    cfg = build(tmp_path, phase2=True, merge=True, third=True)
    (tmp_path/'city.pgm').write_bytes((tmp_path/'course_layout.pgm').read_bytes())
    m = Mission(cfg, CourseMap(tmp_path/'city.pgm'))
    # The latest run stopped both followers with these positions.
    for i, xy in enumerate([(-.821,-.094), (-.452,.734), (-1.519,1.56)]):
        m.pose(i,xy,math.pi,0.)
    plan = GatePassage(m)
    plan.steps = [1, 1, 1]
    plan.side = [-.93, -.10]
    plan.routes[0].insert(1, plan.side)
    plan.steps[0] = 2
    plan.tick()
    for i in (0, 1):
        goal = m.robots[i]['target']
        assert goal
        if i == 1:
            assert goal != list(ENTRY) and goal == plan.follow_goals[i]
        assert math.dist(goal, m.robots[i]['xy']) >= .22
        assert all(math.dist(goal, r['xy']) >= gate.SEPARATION
                   for j, r in enumerate(m.robots) if j != i)

    # Nav2 can accept a short point while still a few centimetres away.
    # Recompute from the actual position once the leader has moved.
    follower = m.robots[1]
    previous = follower['target']
    m.pose(1, [previous[0]+.15, previous[1]], math.pi, 0.)
    follower['nav_status'] = 'arrived'
    m.pose(2, [-1.51, 2.2], math.pi/2, .18)
    m.pose(0, [-.5, -.22], math.pi, .18)
    plan.tick()
    assert follower['target'] == list(ENTRY)
    assert plan.follow_goals[1] is None and plan.steps[1] == 1


def test_wider_pullout_uses_a_shallow_heading(fleet):
    from disaster_city.work_course.merge import pullout, WIDER_PULLOUTS
    mission, _ = fleet
    start = (-.26, -.025)
    lane = [(-.45, .69), ENTRY, THROUGH, CLEAR]
    wide = pullout(mission.grid, start, lane, yaw=-3.06)
    assert tuple(wide) in WIDER_PULLOUTS
    turn = math.atan2(wide[1]-start[1], wide[0]-start[0])
    assert abs(math.remainder(turn+3.06, math.tau)) <= math.radians(35)
    fallback = pullout(mission.grid, start, lane, yaw=math.pi/2)
    assert fallback is None or tuple(fallback) not in WIDER_PULLOUTS
