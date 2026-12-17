"""Single-lane phase 2, offline with no active ROS graph or SSH."""
import json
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


@pytest.mark.parametrize('pose', [(10.,10.,0.), (.15,1.15,0.)])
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


def test_paired3_prepares_active_layout(tmp_path, monkeypatch):
    from disaster_city.work_course import paired, profile

    pose = [.50, .04, math.pi]
    monkeypatch.setenv('COURSE_LIMO_HOST', 'wego@example')
    monkeypatch.setenv('COURSE_THIRD', '1')
    monkeypatch.setattr(paired.subprocess, 'run',
                        lambda *args, **kwargs: SimpleNamespace(stdout=json.dumps(pose)))
    original_build = profile.build
    layouts = []
    monkeypatch.setattr(profile, 'build',
                        lambda **opts: layouts.append(original_build(tmp_path, **opts)) or layouts[-1])
    paired.prepare()
    cfg = layouts[0]
    assert cfg['phase2_paired'] and cfg['phase2_prepared_pose'] == pose
    assert cfg['starts'][0] == pose[:2] and len(cfg['starts']) == 3
    assert cfg['tasks'][3]['xy'] == [-1.08, 4.05]
    assert cfg['tasks'][3]['crew_escalation']['work_position'] == [-1.55, 3.78]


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
    plan.yielded.add(0)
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
    plan.steps[2] = len(plan.routes[2])-1
    m.assign(2, "survey", plan.routes[2][-1])
    m.pose(0, [.2, -.13], 0., .18)
    m.assign(0, 'survey', [.55, -.13])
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


def test_idle_robot_can_survey_while_peer_is_busy(tmp_path):
    from disaster_city.work_course.search import Search
    cfg = build(tmp_path, phase2=True, merge=True, third=True)
    (tmp_path/'city.pgm').write_bytes((tmp_path/'course_layout.pgm').read_bytes())
    m = Mission(cfg, CourseMap(tmp_path/'city.pgm'))
    m.phase = 'RUNNING'
    m.pose(0, [-1.4,1.4], math.pi/2, .1)
    m.pose(1, [-1.395,2.36], math.pi/2, 0.)
    m.pose(2, [-1.46,3.72], math.pi/2, .15)
    m.assign(0, 'survey', [-.78,1.58])
    m.assign(2, 'survey', [-.30,5.15])
    search = Search(m)
    search.gate.cleared = [False, True, True]
    search.gate.steps[0] = len(search.gate.routes[0])-1
    search.policy.decide = lambda *args, **kwargs: []
    search.allocate()
    lead = m.robots[1]
    assert lead['role'] == 'survey'
    assert lead['target'][1] >= search.exit_survey_minimum()
    assert any(e['kind'] == 'fallback_survey' and e['robot'] == 1 for e in m.events)
    assert m.robots[0]['target'] == [-.78,1.58]
    assert m.robots[2]['target'] == [-.30,5.15]


def test_blue_does_not_follow_into_lower_corner(tmp_path):
    cfg = build(tmp_path, phase2=True, merge=True, third=True)
    (tmp_path/'city.pgm').write_bytes((tmp_path/'course_layout.pgm').read_bytes())
    mission = Mission(cfg, CourseMap(tmp_path/'city.pgm'))
    mission.pose(0, [-.86, -.18], math.pi, 0.)
    mission.pose(1, [-.82, .71], math.pi, .1)
    mission.pose(2, [-1.51, 1.5], math.pi/2, .1)
    gate_passage = GatePassage(mission)
    gate_passage.steps[0] = 1
    target = gate_passage.open_segment(0, FOLLOW)
    assert target is None or target[1] >= .19
    mission.pose(1, [-1.51, 1.4], math.pi/2, .1)
    target = gate_passage.open_segment(0, FOLLOW)
    assert target is not None and target[1] >= .19


@pytest.mark.parametrize('pair, yellow_busy, expected', [
    ((0,2), False, 2), ((0,2), True, 0), ((1,2), True, 1), ((1,0), False, 0)])
def test_gate_yield_priority(tmp_path, monkeypatch, pair, yellow_busy, expected):
    cfg = build(tmp_path, phase2=True, merge=True, third=True)
    m = Mission(cfg, CourseMap(tmp_path/'city.pgm'))
    for i, pos in enumerate([(-.2,-.1), (-.2,.70), (-1.2,.15)]):
        m.pose(i,pos,0.,0.)
    if yellow_busy:
        m.assign(2, 'survey', [-1.43,.85])
    passage = GatePassage(m)
    points = [(0.20,-.2), (0.20,.85), (-1.5,.35)]
    monkeypatch.setattr(passage, 'yield_point', lambda i, path: points[i])
    passage.choose_yield(*pair)
    assert passage.yielding == expected
    assert passage.routes[expected][0] == points[expected]
    if yellow_busy:
        assert m.robots[2]['target'] == [-1.43,.85]

@pytest.mark.parametrize('pose', [(.41,.05,math.radians(-167.1)), (.20,.17,math.pi),
                                  (.50,.04,0.)])
def test_paired3_stages_followers_around_live_pose(tmp_path, pose):
    cfg = build(tmp_path, phase2=True, merge=True, third=True, prepared_pose=pose)
    assert cfg['starts'][0] == list(pose[:2])
    assert cfg['start_yaws'][0] == pose[2]
    starts = cfg['starts']
    for i in range(len(starts)):
        for j in range(i):
            assert math.dist(starts[i], starts[j]) >= gate.SEPARATION + .06
    for start, preferred in zip(starts[1:], (gate.SECOND_START, gate.THIRD_START)):
        assert math.dist(start, preferred) <= .80
    if math.dist(pose[:2], gate.SECOND_START) < gate.SEPARATION + .06:
        assert starts[1] != list(gate.SECOND_START)


def test_sim3_blue_rechecks_unvisited_floor_after_last_rescue(tmp_path):
    from disaster_city.work_course.search import Search
    cfg = build(tmp_path, phase2=True, merge=True, third=True)
    (tmp_path/'city.pgm').write_bytes((tmp_path/'course_layout.pgm').read_bytes())
    grid = CourseMap(tmp_path/'city.pgm')
    m = Mission(cfg, grid)
    m.phase = 'RUNNING'
    search = Search(m)
    search.gate.cleared = [True]*3
    grid.inspected[:] = True
    grid.scan_coverage[:] = 2
    for i, pos in enumerate([(-.04, 5.21), (-1.15, 4.45), (-1.50, 3.64)]):
        m.pose(i, pos, math.pi, 0.)
        grid.visited |= np.hypot(grid.x-pos[0], grid.y-pos[1]) <= .23
    m.discover(3, 'yolo', 1)
    fire = m.jobs['3']
    fire.update(minimum=2, maximum=2, state='paused', escalated=True)
    fire['work_positions'].append(fire['crew_escalation']['work_position'])
    for slot, point in enumerate(fire['work_positions']):
        m.assign(slot+1, 'work', point, '3', slot)
    blue = m.robots[0]
    search.allocate()
    assert blue['role'] == 'survey' and grid.visible(blue['xy'], blue['target'])
    assert math.dist(blue['xy'], blue['target']) >= .65
    assert not grid.visited[grid.cell(blue['target'])[::-1]]
    assert all(other['task']=='3' and math.dist(blue['target'], other['target']) >= gate.SEPARATION
               for other in m.robots[1:])
    assert any(e['kind']=='fallback_survey' and e['robot']==0 for e in m.events)
    # No artificial patrol when no new viewpoints remain.
    grid.visited[:] = True
    m.assign(0, 'idle')
    m.time += 2
    search.allocate()
    assert blue['target'] is None and '추가 탐색지' in search.activity(blue)


def test_going_bubble_stays_on_helper_in_front_of_task_panel(tmp_path):
    from disaster_city.task_visuals import bubble_position, render_speech_bubble
    pos = [.3, 2.5]
    h = .51
    x, top, z = bubble_position(pos, h, above=True)
    assert x == pos[0] and top-h == pytest.approx(pos[1]+.2)
    assert z > bubble_position(pos, .50)[2] > .55 + .45
    eye = [1., 3., 6.]
    x, top, z = bubble_position(pos, h, above=True, eye=eye)
    # The projected tail stays above the right badge even when zoomed.
    scale = (eye[2]-.435)/(eye[2]-z)
    assert eye[0]+(x-eye[0])*scale == pytest.approx(pos[0])
    assert eye[1]+(top-h-eye[1])*scale == pytest.approx(pos[1]+.2)
    render_speech_bubble(tmp_path/'going.png', "I'm going", robot=2, color=gate.COLORS[2])
    image = Image.open(tmp_path/'going.png')
    alpha = np.array(image)[:, :, 3]
    assert alpha[243, 256] and np.count_nonzero(alpha[243]) < 40
    assert np.count_nonzero(alpha[10]) > 300


def test_sim3_blue_uses_free_approach_before_another_pullout(tmp_path):
    cfg = build(tmp_path, phase2=True, merge=True, third=True)
    (tmp_path/'city.pgm').write_bytes((tmp_path/'course_layout.pgm').read_bytes())
    m = Mission(cfg, CourseMap(tmp_path/'city.pgm'))
    m.pose(0, [-.26, -.01], math.pi, 0.)
    m.pose(1, [-1.15, .73], math.pi, .15)
    m.pose(2, [-1.52, 1.55], math.pi/2, .18)
    m.assign(1, 'survey', list(ENTRY))
    m.assign(2, 'survey', list(CLEAR))
    plan = GatePassage(m)
    plan.steps[0] = 1
    plan.advance(0)
    goal = m.robots[0]['target']
    assert goal and goal == plan.follow_goals[0]
    assert plan.yielding is None and goal[1] > m.robots[0]['xy'][1]
    assert math.dist(goal, m.robots[1]['xy']) >= gate.SEPARATION+.08
    # A blocked lane still cannot be entered.
    m.pose(1, [-.62, .64], math.pi, .12)
    assert plan.open_segment(0, FOLLOW) is None


def test_sim3_short_follow_goal_stops_before_gate_instead_of_inside(tmp_path):
    cfg = build(tmp_path, phase2=True, merge=True, third=True)
    (tmp_path/'city.pgm').write_bytes((tmp_path/'course_layout.pgm').read_bytes())
    m = Mission(cfg, CourseMap(tmp_path/'city.pgm'))
    for i, xy in enumerate([(-1.15, .20), (-1.4, 1.99), (-1.25, 3.4)]):
        m.pose(i, xy, math.pi/2, .15)
    plan = GatePassage(m)
    assert plan.routes[0][2:4] == [list(ENTRY), list(THROUGH)]
    plan.steps[0] = 3
    goal = plan.open_segment(0, THROUGH)
    assert goal and goal[1] <= ENTRY[1]
    assert goal[1] + .16 < gate.WALL_Y-gate.WALL_WIDTH/2
    # Once the leader leaves the lane, the far side is one continuous leg.
    m.pose(0, goal, math.pi/2, 0.)
    m.pose(1, [-1.36, 2.6], math.pi/2, .17)
    plan.advance(0)
    assert m.robots[0]['target'] == list(THROUGH)


def test_gate_controller_is_only_for_three_robot_simulation(tmp_path):
    assert gate.three_robot_sim(build(tmp_path, phase2=True, merge=True, third=True))
    assert not gate.three_robot_sim(build(tmp_path, phase2=True, merge=True))
    assert not gate.three_robot_sim(build(tmp_path, phase2=True, merge=True, third=True,
                                         prepared_pose=(*gate.LEAD_START, math.pi)))


def test_sim3_cancelled_follow_does_not_mask_entry_arrival(tmp_path):
    cfg = build(tmp_path, phase2=True, merge=True, third=True)
    (tmp_path/'city.pgm').write_bytes((tmp_path/'course_layout.pgm').read_bytes())
    m = Mission(cfg, CourseMap(tmp_path/'city.pgm'))
    for i, xy in enumerate([(-.75, -.10), (-.91, .60), (-1.27, 4.41)]):
        m.pose(i, xy, math.pi, 0.)
    plan = GatePassage(m)
    plan.steps[1] = 1
    short = plan.open_segment(1, ENTRY)
    assert short is None or math.dist(short, ENTRY) >= .28
    # Nav2 aborted the temporary goal and the mission cleared its target.
    plan.follow_goals[1] = [-1.395, .705]
    m.pose(1, [-1.25, .60], math.pi, 0.)
    plan.advance(1)
    assert plan.follow_goals[1] is None and m.robots[1]['target'] == list(ENTRY)
    m.pose(1, [-1.388, .764], 2.08, 0.)
    m.robots[1]['nav_status'] = 'arrived'
    plan.advance(1)
    assert m.robots[1]['target'] == list(THROUGH)
