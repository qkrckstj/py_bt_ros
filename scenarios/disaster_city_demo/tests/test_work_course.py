"""Exercise the real checkpoint, two robots, and map growth without ROS hardware."""
import math

import numpy as np
from PIL import Image

from disaster_city.engine import Mission
from disaster_city.work_course.mapping import CourseMap
from disaster_city.work_course.profile import ASSETS, build
from disaster_city.work_course.search import Search


def test_two_robot_hidden_course(tmp_path):
    cfg=build(tmp_path)
    grid=CourseMap(tmp_path/'city.pgm')
    mission=Mission(cfg,grid)
    mission.phase='RUNNING'
    search=Search(mission)
    for robot in mission.robots:
        robot['ready']=True
    for task in cfg['tasks']:
        col,row=grid.cell(task['xy'])
        assert grid.pixels[row,col]==205
    initial_unknown=np.count_nonzero(grid.pixels==205)
    truth=np.array(Image.open(ASSETS/'map.pgm'))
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
            grid.scan((*pos,0),ranges.tolist(),-math.pi,math.pi/180,.05,10.)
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
                robot['xy']=list(pos)
        search.tree.tick()
        mission.advance(1.)
        if mission.phase!='RUNNING':
            break
    assert mission.phase=='COMPLETE'
    assert {j['kind'] for j in mission.jobs.values() if j['state']=='done'}=={'person','fire'}
    assert {e['robot'] for e in mission.events if e['kind']=='policy_action'}=={0,1}
    assert np.count_nonzero(grid.pixels==205)<initial_unknown
    assert all(grid.prior[grid.cell(r['xy'])[1],grid.cell(r['xy'])[0]]==205 for r in mission.robots)
