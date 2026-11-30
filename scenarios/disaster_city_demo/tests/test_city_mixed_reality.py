import json,math
from pathlib import Path
from disaster_city.grid import CityGrid
from disaster_city.engine import Mission
from disaster_city.allocation import TeamActions
from disaster_city.mixed_reality import PhysicalLimits,local_pose,map_pose
P=Path(__file__).parents[1]/'disaster_city/profiles/mr20_known'
def test_coordinates_and_footprint():
    c=json.loads((P/'mixed_reality.json').read_text());world=PhysicalLimits(c['physical_bounds']);local=PhysicalLimits(c['local_bounds'])
    for p in [(-9.5,-9.5,math.pi/2),(-8,-8,0),(-5.4,-5.4,1)]:
        q=local_pose(p,c['display_anchor']);back=map_pose(q,c['display_anchor'])
        assert math.dist(p[:2],back[:2])<1e-9
        assert world.pose_safe(p,.04) and local.pose_safe(q,.04)
    assert not world.pose_safe((-5.1,-6),.04)
def test_allocator_cannot_recruit_physical_robot_outside_region():
    c=json.loads((P/'scenario.json').read_text());g=CityGrid(P/'city.pgm');m=Mission(c,g)
    for r in m.robots:r['ready']=True;r['battery']=100
    actions=TeamActions(g,c).candidates(m.observe())
    physical=[p for proposals in actions.values() for p in proposals if p[0]==0]
    assert physical
    for _,role,p,jid,_ in physical:
        assert role=='work' and jid in ('7','8','9')
        assert -9.66<=p[0]<=-5.34 and -9.66<=p[1]<=-5.34
    m.assign(0,'work',[-4,-6],'0',0)
    assert m.robots[0]['role']=='idle'
def test_route_search_stays_inside():
    g=CityGrid(P/'truth.pgm');limits=PhysicalLimits((-10,-10,-5,-5))
    for y in range(g.height):
        for x in range(g.width):
            if not limits.pose_safe(g.center((x,y)),.04):g.free.putpixel((x,y),0)
    path=g.path([-9.5,-9.5],[-8.5,-9.3])
    assert path and limits.path_safe(path)
    assert not g.path([-9.5,-9.5],[-4,-9])
