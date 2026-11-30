"""The measured room constrains robot 1, while virtual crews may enter it."""
import json
import math
import re
from pathlib import Path
from PIL import Image
from disaster_city.grid import CityGrid
from disaster_city.engine import Mission
from disaster_city.allocation import TeamActions
from disaster_city.build_real_room import blocks

P=Path(__file__).parents[1]/'disaster_city/profiles/mr20_real_room'

def config():return json.loads((P/'scenario.json').read_text())

def test_measured_scale_and_boundaries():
    a=json.loads((P/'alignment.json').read_text());im=Image.open(P/'room_aligned.pgm')
    assert a['scale']==1 and a['output_resolution_m']==.05
    assert a['room_size_m']==[im.width*.05,im.height*.05]
    assert len(a['side_wall_columns'])==2
    import numpy as np
    from scipy.ndimage import binary_dilation
    pixels=np.asarray(im);unknown=(pixels>=80)&(pixels<=240)
    assert not np.any((pixels>240)&binary_dilation(unknown,structure=np.ones((3,3))))
    c=config();g=CityGrid(P/'truth.pgm');physical=g.for_robot(0,c)
    outside=c['starts'][1];inside=c['starts'][0]
    assert g.for_robot(1,c) is g
    assert g.path(outside,inside)
    assert not physical.path(inside,outside)
    for t in c['tasks']:
        if t.get('mr_area'):
            for point in t['work_positions']:
                assert physical.path(inside,point)
                assert g.path(outside,point)

def test_physical_allocations_use_measured_map():
    c=config();g=CityGrid(P/'city.pgm');m=Mission(c,g)
    for r in m.robots:r.update(ready=True,battery=100.)
    actions=TeamActions(g,c);options=actions.candidates(m.observe())
    proposals=[p for ps in options.values() for p in ps if p[0]==0]
    assert proposals
    for _,_,target,_,_ in proposals:
        assert math.isfinite(actions.distance(m.robots[0],m.robots[0]['xy'],target))
    # An in-bounds point inside the measured side wall is still forbidden.
    m.assign(0,'work',[-9.65,-6.5],'7',0)
    assert m.robots[0]['role']=='idle'
    assert m.events[-1]['kind']=='physical_route_rejected'

def test_virtual_boundary_has_no_collision_and_assets_are_reused():
    text=(P/'city.wbt').read_text();nodes=blocks(text)
    boundary=[node for name,_,_,_,node in nodes if name.startswith('REAL_ROOM_BOUNDARY_')]
    solid=[node for name,_,_,_,node in nodes if name.startswith('REAL_ROOM_OBSTACLE_')]
    assert boundary and all('boundingObject' not in n for n in boundary)
    assert solid and all('boundingObject' in n for n in solid)
    defs=re.findall(r'\bDEF\s+(\w+)',text);uses=set(re.findall(r'\bUSE\s+(\w+)',text))
    assert len(defs)==len(set(defs)) and uses<=set(defs)
    assert 'MR_ROOM_SMALL_DEBRIS_0' in defs and 'MR_ROOM_FIRE_INCIDENT' in defs
    assert not any(t['kind'].startswith('MR ') for t in config()['tasks'])
