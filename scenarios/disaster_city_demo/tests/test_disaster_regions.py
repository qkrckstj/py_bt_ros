import copy
import json
from pathlib import Path
from disaster_city.engine import Mission
from disaster_city.regions import RegionDistancePolicy

class OpenGrid:
    def distance(self,a,b):
        import math
        return math.dist(a,b)
    def visible(self,a,b):return True

def fixture():
    cfg=json.loads((Path(__file__).resolve().parents[1]/'disaster_city/profiles/junyong_10_regions/scenario.json').read_text())
    cfg['initial_battery']=[100]*10
    cfg['prior_excludes_incidents']=False
    m=Mission(cfg,OpenGrid());m.phase='RUNNING'
    for r in m.robots:r['ready']=True
    return cfg,m

def test_private_tasks_do_not_change_initial_allocation():
    cfg,m=fixture();other=copy.deepcopy(cfg)
    other['tasks']=[dict(kind='fire',xy=[100,100])]
    a=RegionDistancePolicy(OpenGrid(),cfg);b=RegionDistancePolicy(OpenGrid(),other)
    assert a.decide(m.observe())==b.decide(m.observe())
    assert 'tasks' not in a.cfg
    assert m.observe()['tasks']=={}

def test_atomic_crew_preserves_exploration_and_region_ownership():
    cfg,m=fixture();p=RegionDistancePolicy(OpenGrid(),cfg)
    proposals=p.decide(m.observe())
    assert len(proposals)==10
    assert len(set(p.owners.values()))==9
    for i,role,target,j,s in proposals:m.assign(i,role,target,j,s)
    task=copy.deepcopy(cfg['tasks'][0]);task.update(xy=[-8,-10],work_positions=[[-8,-10],[-7,-10],[-6,-10],[-5,-10]],seconds=10,progress_s=0,state='pending',assigned=0,arrived=0,working=0)
    m.jobs={'0':task}
    dispatch=p.decide(m.observe())
    crew=[x for x in dispatch if x[1]=='work']
    assert len(crew)==2
    assert len({x[4] for x in crew})==2
    assert all(r['id'] in p.owners for r in m.robots if r['id'] not in {x[0] for x in crew})

def test_hidden_fire_growth_and_discovery_do_not_reset_progress():
    cfg,m=fixture();cfg['tasks']=[copy.deepcopy(cfg['tasks'][0])]
    m.time=100
    m.pose(0,cfg['tasks'][0]['work_positions'][0],0,0);m.advance(1)
    j=m.jobs['0'];assert j['seconds']>=90
    j['progress_s']=5
    m.advance(1)
    assert m.jobs['0']['progress_s']==5

def test_line_of_sight_required_for_discovery():
    cfg,m=fixture();m.grid.visible=lambda a,b:False
    m.pose(0,cfg['tasks'][0]['work_positions'][0],0,0);m.advance(1)
    assert m.jobs=={}

def test_work_area_accepts_nav_arrival_offset_and_checks_walls_and_speed():
    cfg,m=fixture();j=copy.deepcopy(cfg['tasks'][5]);j.update(progress_s=0,state='pending',assigned=0,arrived=0,working=0)
    m.jobs['5']=j
    for i in range(3):
        p=j['work_positions'][i]
        m.assign(i,'work',p,'5',i);m.pose(i,[p[0]-.43,p[1]],0,0)
    m.advance(1)
    assert j['working']==3 and j['progress_s']==1
    m.pose(0,m.robots[0]['xy'],0,.2);m.advance(1)
    assert j['working']==0 and j['progress_s']==1
    m.pose(0,m.robots[0]['xy'],0,0);m.grid.visible=lambda a,b:False;m.advance(1)
    assert j['working']==0 and j['progress_s']==1

def test_prior_omits_incidents_keeps_normal_utilities_and_observes_locally():
    from disaster_city.grid import CityGrid
    from disaster_city.perception import RangeObservation
    root=Path(__file__).resolve().parents[1]/'disaster_city/profiles/junyong_10_regions'
    belief,truth=CityGrid(root/'city.pgm'),CityGrid(root/'truth.pgm')
    def pixel(g,p):return g.image.getpixel((int((p[0]+15)/.05),int((15-p[1])/.05)))
    for p in ([3.33,-8.43],[0.55,1.55],[.95,11.75],[-12.7,9.27]):
        assert pixel(belief,p)>200 and pixel(truth,p)<200
    for p in ([5.85,4.8],[-3.88,4.48],[-10,12]):assert pixel(belief,p)<200
    sensor=RangeObservation(belief,truth)
    before=belief.image.tobytes()
    sensor.update([dict(id=0,ready=True,xy=[2,-10])])
    assert sensor.revision==1 and before!=belief.image.tobytes()
    assert pixel(belief,[.95,11.75])>200  # distant incident is still hidden
    cfg=json.loads((root/'scenario.json').read_text());m=Mission(cfg,belief,truth)
    assert m.observe()['tasks']=={}  # utility geometry does not reveal repair state
