import json
from pathlib import Path
from disaster_city.demo_sequence import RealDebrisFirst
from disaster_city.engine import Mission
from disaster_city.grid import CityGrid
from disaster_city.allocation import KnownScheduler

P = Path(__file__).parents[1]/'disaster_city/profiles/mr20_real_room_ppo7'

def setup():
    cfg=json.loads((P/'scenario.json').read_text());g=CityGrid(P/'city.pgm');m=Mission(cfg,g)
    for r in m.robots:r.update(ready=True,battery=100.)
    return m,RealDebrisFirst(KnownScheduler(g,cfg),g,cfg)

def test_real_debris_then_exactly_one_virtual_fire_partner():
    m,p=setup();proposals=p.decide(m.observe())
    assert any(x[0]==0 and x[3]=='3' for x in proposals)
    assert not any(x[3]=='0' for x in proposals)
    assert p.helper is not None
    assert not any(x[0]==p.helper for x in proposals)
    for x in proposals:
        if x[1]=='work':m.assign(*x)
    m.jobs['3']['state']='done';m.assign(0,'idle')
    proposals=p.decide(m.observe());fire=[x for x in proposals if x[3]=='0']
    assert len(fire)==2 and {x[0] for x in fire}=={0,p.helper}
    for x in fire:m.assign(*x)
    assert not any(x[3]=='0' for x in p.decide(m.observe()))

def test_navigation_cooldown_and_blocked_target_are_respected():
    m,p=setup();m.robots[0]['cooldown']=100
    assert not any(x[0]==0 for x in p.decide(m.observe()))
    m.robots[0]['cooldown']=0
    m.robots[0]['blocked_targets']=[{'xy':m.jobs['3']['work_positions'][0],'until':100}]
    assert not any(x[0]==0 for x in p.decide(m.observe()))

def test_navigation_failure_can_reassign_same_goal_next_cycle():
    m,p=setup()
    goal=m.jobs['3']['work_positions'][0]
    m.assign(0,'work',goal,'3',0)
    m.failed(0,m.robots[0]['version'])
    assert m.robots[0]['cooldown'] <= m.time
    assert not m.robots[0].get('blocked_targets')
    assert any(x[0]==0 and x[2]==goal and x[3]=='3' for x in p.decide(m.observe()))
