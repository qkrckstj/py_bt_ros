"""Exercise the real checkpoint, two robots, and map growth without ROS hardware."""
import math

import numpy as np
import pytest
from PIL import Image

from disaster_city.engine import Mission
from disaster_city.work_course import PEER_MAP_RADIUS
from disaster_city.work_course.door_localization import DoorLocalization, laser_pose
from disaster_city.work_course.mapping import CourseMap
from disaster_city.work_course.profile import ASSETS, build
from disaster_city.work_course.search import Search


def test_phase_two_mixed_profile_uses_current_start_and_keeps_route_clear(tmp_path):
    default = build(tmp_path / 'default', real=True, phase2=True)
    actual = (1.45, .40, math.radians(-161.))
    output = tmp_path / 'prepared'
    cfg = build(output, real=True, phase2=True, prepared_pose=actual)
    assert cfg['phase2_prepared_pose'] == list(actual)
    assert cfg['starts'][0] == list(actual[:2])
    assert cfg['start_yaws'][0] == actual[2]
    assert math.dist(*cfg['starts']) > PEER_MAP_RADIUS
    for asset in ('city.pgm', 'course_layout.pgm', 'city.wbt'):
        assert (output / asset).read_bytes() == (tmp_path / 'default' / asset).read_bytes()
    grid = CourseMap(output / 'city.pgm')
    search = Search(Mission(cfg, grid))
    assert grid.anchor(cfg['starts'][1])[0] == grid.cell(cfg['starts'][1])
    assert search.next_exit_waypoint(0, actual[:2]) == [.39, .05]
    assert cfg['charge_xy'] == default['charge_xy']


def test_stationary_door_localization():
    door_pose = (.78, .075, math.radians(-176.3))
    mount = (.103, 0., 0.)
    matcher = DoorLocalization(ASSETS / 'map.pgm', (-3.32, -1.82), .05,
                               (door_pose[:2], (1.45, .54)), door_pose[2])
    angles = np.linspace(-math.radians(110), math.radians(110), 411)
    steps = np.arange(.10, 2.55, .01)
    x, y, yaw = laser_pose(door_pose, mount)
    xx = x + np.cos(angles[:, None] + yaw) * steps
    yy = y + np.sin(angles[:, None] + yaw) * steps
    occupied = matcher.sample(matcher.occupied, xx, yy, 0) > .5
    ranges = np.where(occupied.any(axis=1), steps[occupied.argmax(axis=1)], np.inf)
    pose, report = matcher.estimate([ranges] * 12, angles[0], angles[1] - angles[0], mount)
    assert report['state'] == 'accepted'
    assert math.dist(pose[:2], door_pose[:2]) < .05
    assert abs(pose[2] - door_pose[2]) < math.radians(5)
    pose, report = matcher.estimate([np.full_like(ranges, np.inf)] * 12,
                                    angles[0], angles[1] - angles[0], mount)
    assert pose is None
    assert report['state'] == 'insufficient_scan'


def test_nearby_door_candidates_are_grouped_without_merging_distant_poses():
    matcher = DoorLocalization.__new__(DoorLocalization)
    matcher.x = np.array([[0.], [.10], [.20], [.6]])
    matcher.y = np.zeros_like(matcher.x)
    matcher.yaws = np.array([0.])
    scores = np.array([[.03, .031, .032, .10]])
    inliers = np.ones_like(scores)
    pose, _, margin, _, nearby = matcher.select_pose(scores, inliers)
    assert pose == (.10, 0., 0.)
    assert nearby == 3
    assert margin > .012

    scores[0, -1] = .033
    pose, _, margin, _, nearby = matcher.select_pose(scores, inliers)
    assert pose == (.10, 0., 0.)
    assert nearby == 3
    assert margin < .012


@pytest.mark.parametrize("real", [False, True])
@pytest.mark.parametrize("phase2", [False, True])
def test_two_robot_hidden_course(tmp_path,real,phase2):
    cfg=build(tmp_path,real=real,phase2=phase2)
    cfg.update(seed=13, horizon_s=240)
    assert [t['kind'] for t in cfg['tasks']]==['person','person','fire','fire']
    if phase2:
        assert cfg['starts']==[[.78,.075],[1.45,.54]]
        assert cfg['phase2_manual_start'] and not cfg['starts_outside']
    else:
        assert cfg['starts']==[[.08,.46],[-.60,.70]]
        assert cfg['starts_outside']
    assert math.dist(*cfg['starts']) > .7
    grid=CourseMap(tmp_path/'city.pgm')
    for sx, sy in ((.08, .46), (-.60, .70)):
        pad = (grid.x - sx)**2 + (grid.y - sy)**2 <= .32**2
        assert np.all(grid.prior[pad] == (205 if phase2 else 254))
    assert all(grid.anchor(p)[0] == grid.cell(p) for p in cfg['starts'])
    mission=Mission(cfg,grid)
    mission.phase='RUNNING'
    search=Search(mission)
    for robot in mission.robots:
        robot['ready']=True
    for task in cfg['tasks']:
        col,row=grid.cell(task['xy'])
        assert grid.pixels[row,col]==205
    initial_unknown=np.count_nonzero(grid.pixels==205)
    truth=np.array(Image.open(tmp_path/'course_layout.pgm'))
    col, row = grid.cell([-.215, 2.925])
    assert truth[row, col] == 0
    assert grid.prior[row, col] == (205 if phase2 else 0)
    # The full map belongs only to the simulator's ray caster.
    angles=np.arange(360)*math.pi/180-math.pi
    steps=np.arange(.025,2.1,.025)
    dx=np.cos(angles[:,None])*steps
    dy=np.sin(angles[:,None])*steps

    for _ in range(300):
        for robot in mission.robots:
            pos=robot['xy']
            ix=((pos[0]+dx-grid.origin[0])/grid.resolution).astype(int).clip(0,truth.shape[1]-1)
            iy=((grid.top-pos[1]-dy)/grid.resolution).astype(int).clip(0,truth.shape[0]-1)
            hit=truth[iy,ix]<200
            ranges=np.where(hit.any(axis=1),steps[hit.argmax(axis=1)],np.inf)
            grid.scan((*pos,0),ranges.tolist(),-math.pi,math.pi/180,.05,10.,robot_id=robot["id"])
            path=grid.path(pos,robot['target']) if robot['target'] else []
            robot['speed']=0.
            if path and not mission.in_work_area(robot):
                budget=.15
                for waypoint in path[1:]:
                    distance=math.dist(pos,waypoint)
                    if distance>budget:
                        pos=[a+(b-a)*budget/distance for a,b in zip(pos,waypoint)]
                        break
                    budget-=distance
                    pos=waypoint
                robot['speed']=math.dist(robot['xy'],pos)
                if robot['speed']>1e-6:
                    robot['yaw']=math.atan2(pos[1]-robot['xy'][1],pos[0]-robot['xy'][0])
                robot['xy']=list(pos)
        search.tree.tick()
        if phase2 and not search.exited(0):
            assert not mission.jobs
            assert not any(e['kind']=='policy_action' for e in mission.events)
            assert mission.robots[1]['target'] is None
        if phase2 and not search.exited(1):
            assert all(e['robot']==0 for e in mission.events if e['kind']=='policy_action')
        for robot in mission.robots:
            if search.exited(robot['id']) and robot['role']=='survey':
                col,row=grid.cell(robot['target'])
                assert not grid.room[row,col]
        mission.advance(1.)
        if mission.phase!='RUNNING':
            break
    exits=[e for e in mission.events if e['kind']=='room_exited']
    if phase2:
        assert [e['robot'] for e in exits]==[0,1]
        first_follow=next(e for e in mission.events if e['kind']=='assignment' and e['robot']==1)
        first_search=next(e for e in mission.events if e['kind']=='policy_action')
        assert first_follow['time_s']==exits[0]['time_s']
        assert exits[0]['time_s']<=first_search['time_s']<exits[1]['time_s']
        assert first_search['robot']==0
    else:
        assert not exits
    assert mission.phase=='COMPLETE'
    assert len(cfg['tasks'])==4
    assert sum(j['kind']=='person' and j['state']=='done' for j in mission.jobs.values())==2
    assert sum(j['kind']=='fire' and j['state']=='done' for j in mission.jobs.values())==2
    assert {e['robot'] for e in mission.events if e['kind']=='policy_action'}=={0,1}
    if phase2:
        near_wall_center = np.hypot(grid.x + .215, grid.y - 2.925) < .15
        assert np.any(grid.pixels[near_wall_center] == 0)
    assert np.count_nonzero(grid.pixels==205)<initial_unknown
    assert all(not grid.room[grid.cell(r['xy'])[1],grid.cell(r['xy'])[0]] for r in mission.robots)


def test_peer_return_is_not_a_wall_or_clear_line_of_sight(tmp_path):
    build(tmp_path)
    grid=CourseMap(tmp_path/'city.pgm')
    x,y=grid.center(grid.cell([-1.,2.]))
    peer=[x+1.,y]
    def value(dx,dy):
        col,row=grid.cell([x+dx,y+dy])
        return grid.pixels[row,col]
    # Equal range east and north. Only the eastern return belongs to a LIMO.
    scan=((x,y,0.),[1.]*360,-math.pi,math.pi/180,.05,10.)
    grid.scan(*scan,peer_xy=peer)
    assert value(.5,0.)==254
    assert value(1.,0.)==205
    assert value(1.25,0.)==205
    assert value(0.,1.)==0
    grid.scan(*scan)
    assert value(1.,0.)==0


def test_survey_stays_on_idle_robots_side(tmp_path):
    build(tmp_path)
    grid=CourseMap(tmp_path/'city.pgm')
    idle=dict(xy=[-1.7,2.4],ready=True,role='idle')
    busy=dict(xy=[-.79,-.25],ready=True,role='survey',target=[-.84,-.34])
    for r in [idle,busy]:
        grid.scan((*r['xy'],0.),[np.inf]*360,-math.pi,math.pi/180,.05,10.)
    sites=grid.sites([idle,busy],[])
    assert sites
    for p in sites:
        assert math.dist(p,idle['xy'])<=math.dist(p,busy['xy'])
        assert min(math.dist(p,q) for q in [busy['xy'],busy['target']])>=.8


def test_sim_fire_escalates_once_and_requires_two_arrivals(tmp_path):
    cfg=build(tmp_path)
    grid=CourseMap(tmp_path/'city.pgm')
    mission=Mission(cfg,grid)
    mission.phase='RUNNING'
    for xy in [[1.,.1],[0.,1.],[0.,2.5],[0.,4.],[0.,5.]]:
        grid.scan((*xy,0.),[np.inf]*360,-math.pi,math.pi/180,.05,10.)
    search=Search(mission)
    near,far=cfg['tasks'][2:]
    assert near['seconds']==10 and far['seconds']==30
    assert near['xy']==[-.27,1.50]
    assert cfg['tasks'][1]['xy']==[-.30,5.15]
    assert cfg['tasks'][1]['work_positions']==[[-.30,5.15]]
    assert far['xy']==[.82,4.30]
    assert [round(v,2) for v in far['work_positions'][0]]==[.27,4.30]
    assert math.dist(far['work_positions'][0],far['crew_escalation']['work_position'])>.9
    trigger=far['crew_escalation']['progress_s']
    assert 24. <= trigger <= 26.
    for i,fire in [(2,near),(3,far)]:
        point=fire['work_positions'][0]
        grid.scan((*point,0.),[np.inf]*360,-math.pi,math.pi/180,.05,10.,robot_id=0)
        mission.pose(0,point,0.,0.)
        search.detect()
        search.allocate()
        assert mission.robots[0]['task']==str(i) and mission.robots[0]['slot']==0
        assert mission.jobs[str(i)]['minimum']==mission.jobs[str(i)]['maximum']==1
        if i==2:
            mission.advance(near["seconds"]-1.)
            assert mission.jobs['2']['state']=='working'
            mission.advance(1.)
            assert mission.jobs['2']['state']=='done'

    job=mission.jobs['3']
    original=mission.robots[0]['target']
    mission.advance(trigger-.01)
    assert job['state']=='working'
    mission.advance(.5)
    assert job['progress_s']==trigger and job['state']=='paused'
    assert job['minimum']==job['maximum']==2
    mission.pose(1,[.65,4.5],0.,0.)
    mission.assign(1,'survey',[.9,5.25])
    search.allocate()
    assert mission.robots[0]['target']==original
    assert mission.robots[1]['task']=='3' and mission.robots[1]['slot']==1
    mission.advance(5.)
    assert job['progress_s']==trigger and job['arrived']==1
    point=job['work_positions'][1]
    mission.pose(1,point,0.,.1)
    mission.advance(1.)
    assert job['progress_s']==trigger
    mission.pose(1,point,0.,0.)
    mission.advance(job['seconds']-trigger)
    assert job['state']=='done' and job['progress_s']==far['seconds']
    assert len(far['work_positions'])==1
    assert [e['kind'] for e in mission.events if e.get('task')=='3' and e['kind'] in
            ('started','fire_escalated','resumed','completed')]==['started','fire_escalated','resumed','completed']


def test_forward_survey_and_dead_end_turnaround(tmp_path):
    build(tmp_path)
    grid=CourseMap(tmp_path/'city.pgm')
    follower=dict(xy=[.04,.44],yaw=math.radians(110),ready=True,role='idle')
    lead=dict(xy=[-1.07,3.23],ready=True,role='survey',target=[-1.99,2.76])
    origin=follower['xy']
    grid.scan((*origin,0.),[np.inf]*360,-math.pi,math.pi/180,.05,10.)
    # With no unknown area left to map, nearby uninspected floor still matters.
    grid.pixels[grid.pixels==205] = 0
    # Several points compete, including a tiny sideways step and a wall edge.
    from scipy.ndimage import distance_transform_edt
    clearance=distance_transform_edt(grid.pixels>240)*grid.resolution
    sites=grid.sites([lead,follower],[lead['target']])
    assert sites
    for p in sites:
        col,row=grid.cell(p)
        assert .7<=math.dist(origin,p)<=1.8 and clearance[row,col]>=.32
        bearing=math.atan2(p[1]-origin[1],p[0]-origin[0])
        assert abs(math.remainder(bearing-follower['yaw'],math.tau))<=math.radians(50)
    # If the only unvisited floor lies behind the LIMO it must still turn back.
    grid.visited |= grid.y>origin[1]-.8
    behind=grid.sites([lead,follower],[lead['target']])
    assert behind and all(p[1]<origin[1] for p in behind)


def test_survey_prefers_distant_unknown_area_over_mapped_floor(tmp_path):
    from scipy.ndimage import distance_transform_edt

    build(tmp_path)
    grid = CourseMap(tmp_path/'city.pgm')
    grid.room = np.zeros(grid.pixels.shape, dtype=bool)
    grid.pixels[:] = 0
    hallway = (grid.x>-2.) & (grid.x<.5) & (grid.y>0.) & (grid.y<3.5)
    grid.pixels[hallway] = 254
    # Open end to the north. The unknown cells east of the hallway are
    # behind a wall and should not count as a nearby frontier.
    grid.pixels[(grid.x>-2.) & (grid.x<.5) & (grid.y>=3.5)] = 205
    grid.pixels[(grid.x>.65) & (grid.y<3.4)] = 205
    grid.free = Image.fromarray(np.uint8(distance_transform_edt(hallway)*grid.resolution>.16)*254)
    robot = dict(xy=[-1.,.6], ready=True, role='idle', yaw=0.)

    col,row = grid.cell([.2,.7])
    assert grid.unknown_view(np.array([[row,col]]), np.array([0.])).item() == 0
    sites = grid.sites([robot],[])
    assert sites
    assert all(p[1]>2.5 and grid.distance(robot['xy'],p)>1.8 for p in sites)


def test_fire_discovery_requires_live_scan_coverage(tmp_path):
    cfg=build(tmp_path)
    grid=CourseMap(tmp_path/'city.pgm')
    mission=Mission(cfg,grid)
    mission.phase='RUNNING'
    search=Search(mission)
    fire=cfg['tasks'][2]['xy']
    pos=[fire[0]-1.25,fire[1]]
    mission.pose(0,pos,0.,0.)
    assert math.dist(pos,fire)>.95
    col,row=grid.cell(fire)
    grid.pixels[row,col]=254
    search.detect()
    assert '2' not in mission.jobs
    grid.scan((*pos,0.),[1.]*360,-math.pi,math.pi/180,.05,10.,robot_id=0)
    search.detect()
    assert '2' not in mission.jobs
    grid.scan((*pos,0.),[2.]*360,-math.pi,math.pi/180,.05,10.,robot_id=0)
    search.detect()
    assert mission.jobs['2']['kind']=='fire'
    assert not grid.scanned_by(fire,1)


def test_survey_candidates_are_split_between_robots(tmp_path):
    cfg=build(tmp_path)
    grid=CourseMap(tmp_path/'city.pgm')
    robots=[dict(id=i,xy=xy,ready=True,role='idle',yaw=math.pi/2)
            for i,xy in enumerate([[-1.,1.2],[.15,1.2]])]
    for robot in robots:
        grid.scan((*robot['xy'],0.),[np.inf]*360,-math.pi,math.pi/180,.05,10.)
    split=cfg['survey_split_x']
    for robot in robots:
        left=robot['id']==0
        sites=grid.sites(robots,[],robot_id=robot['id'],side=(split,left))
        assert sites and all((p[0]<split)==left for p in sites)


def test_camera_robot_requires_confirmed_box_for_discovery(tmp_path):
    from disaster_city.yolo_trigger import Confirmation, associate

    cfg = build(tmp_path)
    cfg.update(yolo_discovery=True, camera_robots=[0, 1])
    grid = CourseMap(tmp_path/'city.pgm')
    mission = Mission(cfg, grid)
    search = Search(mission)
    mission.phase = 'RUNNING'
    target = cfg['tasks'][2]['xy']
    pose = [target[0]-.8, target[1], 0.]
    mission.pose(0, pose[:2], pose[2], 0.)
    grid.scan(pose, [2.]*360, -math.pi, math.pi/180, .05, 10., robot_id=0)
    assert grid.scanned_by(target, 0)
    search.detect()
    assert not mission.jobs

    box = ('fire', (.43,.3,.57,.8), .95)
    track = Confirmation({'fire': .5})
    assert not track.update(1., [box])
    [(kind, confirmed)] = track.update(1.4, [box])
    center = (confirmed[0]+confirmed[2])/2
    assert associate(mission, 'person', 0, center, course=True) is None
    index = associate(mission, kind, 0, center, course=True)
    assert index == 2
    assert mission.discover(index, 'yolo', 0)
    assert not mission.discover(index, 'yolo', 1)
