"""Command mode uses simulated sensing and a barrier for robot1 only."""
import math

import pytest

from disaster_city.engine import Mission
from disaster_city.work_course.mapping import CourseMap
from disaster_city.work_course.paired import Pair
from disaster_city.work_course.profile import build
from disaster_city.work_course.search import Search


@pytest.fixture
def fleet(tmp_path):
    pose = (1.45, .54, -2.35)
    cfg = build(tmp_path, phase2=True, prepared_pose=pose)
    assert cfg['starts'][0] == list(pose[:2])
    assert cfg['start_yaws'][0] == pose[2]
    assert math.dist(*cfg['starts']) >= .75
    assert cfg['simulated_scan_fire_detection']
    mission = Mission(cfg, CourseMap(tmp_path / 'city.pgm'))
    mission.phase = 'RUNNING'
    for i, xy in enumerate(cfg['starts']):
        mission.pose(i, xy, cfg['start_yaws'][i], 0.)
    pair = mission.pair = Pair.__new__(Pair)
    pair.fault = pair.problem = ''
    pair.state = 'ready'
    pair.stopping = False
    return mission, Search(mission), pair


@pytest.mark.parametrize('first', ['virtual', 'physical'])
def test_door_waits_for_both_and_current_command(fleet, first):
    m, search, pair = fleet
    lead = m.robots[0]
    point = search.exit_routes[0][0]
    m.assign(0, 'survey', point)
    pair.dispatch(lead['version'], [*point, -2.7])
    m.pose(0, point, 0., 0.)
    if first == 'virtual':
        lead['nav_status'] = 'arrived'
    else:
        pair.state = 'arrived'
    search.leave_room()
    assert search.exit_steps == [0, 0]
    assert m.robots[1]['target'] is None
    lead['nav_status'] = pair.state = 'arrived'
    pair.version -= 1
    search.leave_room()
    assert search.exit_steps == [0, 0]
    pair.version += 1
    search.leave_room()
    assert search.exit_steps == [1, 0]


def test_work_progress_and_preemption_wait_for_physical_arrival(fleet):
    m, search, pair = fleet
    search.exit_steps = list(map(len, search.exit_routes))
    lead = m.robots[0]
    m.discover(0, 'camera', 0)
    point = m.jobs['0']['work_positions'][0]
    m.grid.pixels[m.grid.cell(point)[1], m.grid.cell(point)[0]] = 254
    m.assign(0, 'work', point, '0', 0)
    m.pose(0, point, 0., 0.)
    lead['nav_status'] = 'work_area'
    pair.dispatch(lead['version'], [*point, 0.])
    with pytest.raises(RuntimeError):
        pair.dispatch(lead['version'] + 1, [0., 0., 0.])
    m.advance(1.)
    assert m.jobs['0']['progress_s'] == 0
    pair.state = 'arrived'
    m.advance(1.)
    assert m.jobs['0']['progress_s'] == 1


def test_stop_supersedes_unsent_goal(fleet):
    m, search, pair = fleet
    pair.dispatch(1, [.39, .05, -2.7])
    pair.stop('link lost')
    assert pair.pending == {'stop': True}
    with pytest.raises(RuntimeError):
        pair.dispatch(2, [-.75, .7, 2.6])


def test_door_start_does_not_backtrack(tmp_path):
    cfg = build(tmp_path, phase2=True, prepared_pose=(.78, .075, -3.08))
    m = Mission(cfg, CourseMap(tmp_path / 'city.pgm'))
    assert Search(m).exit_routes[0] == [[.39, .05], [-.75, .70]]


def test_real_arrival_cannot_release_survey_before_virtual(fleet):
    m, search, pair = fleet
    search.exit_steps = list(map(len, search.exit_routes))
    point = [.39, .05]
    m.assign(0, 'survey', point)
    r = m.robots[0]
    m.pose(0, point, 0., 0.)
    pair.dispatch(r['version'], [*point, 0.])
    pair.state = 'arrived'
    m.robots[1]['ready'] = False
    search.allocate()
    assert r['role'] == 'survey' and r['target'] == point
    assert not search.blocked


@pytest.mark.parametrize('start, expected', [
    ((1.245689, .359367, -2.344), [.78, .075]),
    ((1.49, .60, -2.344), [1.10, .23]),
    ((.97, .10, -3.0), [.39, .05]),
])
def test_paired_first_approach_matches_preparation_and_dispatch(tmp_path, start, expected):
    cfg = build(tmp_path, phase2=True, prepared_pose=start)
    mission = Mission(cfg, CourseMap(tmp_path / 'city.pgm'))
    mission.pose(0, start[:2], start[2], 0.)
    # The doorway is unknown in the prior until the forward scan clears it.
    mission.grid.scan(start, [1.] * 181, -math.pi/2, math.pi/180, .05, 10., robot_id=0)
    search = Search(mission)
    assert search.next_exit_waypoint(0, start[:2]) == expected
    search.leave_room()
    assert mission.robots[0]['target'] == expected
    assert search.is_door_waypoint(expected)
    search.exit_steps[0] = len(search.exit_routes[0]) - 1
    assert not search.is_door_waypoint(search.exit_routes[0][-1])
    search.exit_steps[0] += 1
    assert not search.is_door_waypoint(expected)


def test_paired_dwb_and_door_goal_checkers(tmp_path):
    import runpy
    import xml.etree.ElementTree as ET
    from pathlib import Path

    pytest.importorskip('launch_ros')
    configure = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                                   'scripts/real_work_course.launch.py'))['configure_paired_navigation']
    old = tmp_path / 'stock.xml'
    old.write_text('<root><FollowPath controller_id="FollowPath"/></root>')
    controller = dict(controller_plugins=['FollowPath'], goal_checker_plugins=['normal'],
                      FollowPath=dict(plugin='dwb_core::DWBLocalPlanner', xy_goal_tolerance=.25),
                      normal=dict(xy_goal_tolerance=.25, yaw_goal_tolerance=.25))
    nav = {'default_nav_to_pose_bt_xml': str(old)}
    configure({'controller_server': {'ros__parameters': controller},
               'bt_navigator': {'ros__parameters': nav}}, None, tmp_path)
    assert controller['FollowPath']['xy_goal_tolerance'] == controller['normal']['xy_goal_tolerance'] == .12
    assert controller['normal']['yaw_goal_tolerance'] == .25
    door = ET.parse(tmp_path / 'paired_door.xml').find('.//FollowPath')
    assert ET.parse(nav['default_nav_to_pose_bt_xml']).find('.//FollowPath').get('goal_checker_id') == 'normal'
    assert controller[door.get('goal_checker_id')]['yaw_goal_tolerance'] == pytest.approx(math.radians(35))
    assert controller[door.get('goal_checker_id')]['xy_goal_tolerance'] == .12
    assert 'goal_checker_id' not in old.read_text()


def test_paired3_uses_sim3_gate_and_preserves_live_start(tmp_path):
    from disaster_city.work_course.merge import GatePassage
    from disaster_city.work_course.gate import three_robot_course
    routes = []
    for pose in (None, (.41, .05, math.radians(-167.1))):
        cfg = build(tmp_path, phase2=True, merge=True, third=True, prepared_pose=pose)
        assert three_robot_course(cfg)
        mission = Mission(cfg, CourseMap(tmp_path / 'city.pgm'))
        routes.append(GatePassage(mission).routes)
        if pose:
            assert cfg['starts'][0] == list(pose[:2]) and cfg['start_yaws'][0] == pose[2]
    assert routes[0] == routes[1]
    assert not three_robot_course(dict(cfg, physical_robot_index=0))


def test_paired3_retries_lost_lifecycle_reply_without_extending_validity():
    pytest.importorskip('nav2_msgs')
    from concurrent.futures import Future
    from types import SimpleNamespace
    from disaster_city.work_course.paired_robot import Receiver

    r = Receiver.__new__(Receiver)
    r.check = None
    r.active_until = r.next_check = 0.
    r.bt_status = 'waiting'
    r.bt = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda req: Future())
    r.nav = SimpleNamespace(server_is_ready=lambda: True)
    active = SimpleNamespace(current_state=SimpleNamespace(id=3, label='active'))
    assert r.nav_problem(0.)
    r.check.set_result(active)
    assert not r.nav_problem(.1)
    assert not r.nav_problem(1.)
    lost = r.check
    assert not r.nav_problem(2.) and lost.cancelled()
    assert r.active_until == 3.1
    r.check.set_result(active)
    assert not r.nav_problem(2.1)
    assert not r.nav_problem(3.)
    assert not r.nav_problem(4.)
    assert '시간 초과' in r.nav_problem(5.2)
    r.check.set_result(active)
    assert not r.nav_problem(5.3)
    assert not r.nav_problem(6.3)
    r.check.set_result(SimpleNamespace(current_state=SimpleNamespace(id=2, label='inactive')))
    assert 'inactive' in r.nav_problem(6.4)
    r.nav.server_is_ready = lambda: False
    assert '/navigate_to_pose' in r.nav_problem(6.5)


def test_paired3_no_backtrack_at_approach_or_after_exit(tmp_path):
    from disaster_city.work_course.merge import APPROACH, FOLLOW
    from disaster_city.work_course.gate import WALL_Y
    pose = (*APPROACH, math.pi)
    cfg = build(tmp_path, phase2=True, merge=True, third=True, prepared_pose=pose)
    (tmp_path/'city.pgm').write_bytes((tmp_path/'course_layout.pgm').read_bytes())
    m = Mission(cfg, CourseMap(tmp_path / 'city.pgm'))
    m.pose(0, pose[:2], pose[2], 0.)
    search = Search(m)
    assert search.next_exit_waypoint(0, pose[:2]) == list(FOLLOW)
    search.gate.tick()
    assert m.robots[0]['target'] == list(FOLLOW)
    search.gate.cleared = [True]*3
    assert search.exit_survey_minimum() > WALL_Y


def test_paired3_avatar_controller_switch_does_not_redispatch_real_goal():
    pytest.importorskip('nav2_msgs')
    from types import SimpleNamespace
    from unittest.mock import Mock
    from disaster_city.mission_node import Runtime

    r = dict(version=7, target=[1., 0.], xy=[0., 0.], role='survey', nav_status='navigating',
             state='moving')
    pair = SimpleNamespace(version=7, state='moving', dispatch=Mock())
    nav, follow = Mock(), Mock()
    route = [[0., 0.], [1., 0.]]
    runtime = SimpleNamespace(physical=False, engine=SimpleNamespace(robots=[r], time=1.),
        pair=pair, course=True, course_real=False, versions={0:7}, sending=set(), handles={},
        progress={}, cfg=dict(merge_gate=True, starts=[[], [], []], phase2_paired=True),
        search=SimpleNamespace(exited=lambda i:True), nav_clients=[nav], follow_clients=[follow],
        follow_goal=Mock(), passing=SimpleNamespace(route=lambda i:route, temporary=lambda i:None))
    Runtime.execute(runtime, 0)
    follow.send_goal_async.assert_called_once()
    runtime.sending.clear()
    route = None
    Runtime.execute(runtime, 0)
    nav.send_goal_async.assert_called_once()
    pair.dispatch.assert_not_called()


def test_paired3_virtual_retreat_when_short_pullout_is_blocked():
    from disaster_city.work_course import passing
    from types import SimpleNamespace
    import numpy as np
    # A narrow straight strip has no lateral pullout. Yellow can retreat
    # past the end of blue's route along y, keeping wall clearance.
    grid = SimpleNamespace(cell=lambda p: (round(40+20*p[0]),round(40+20*p[1])),
                           visible=lambda a,b: True)
    clearance = np.zeros((81,81))
    clearance[:,39:42] = .30
    robot = dict(xy=[0.,0.], yaw=math.pi/2)
    peers = [[0.,-.75]]
    lane = [[0., y] for y in np.arange(-.75, .36, .05)]
    own = [[0.,0.], [0.,-.3]]
    assert passing.passing_point(grid, clearance, robot, peers, lane, own) is None
    assert passing.passing_point(grid, clearance, robot, peers, lane, own, retreat=True)
