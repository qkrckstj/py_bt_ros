import copy
from tests.test_disaster_regions import fixture
from disaster_city.yolo_trigger import TASK_KIND, Confirmation

def test_all_seven_classes_map_to_task_types():
    cfg,_=fixture()
    assert set(TASK_KIND.values())=={t['kind'] for t in cfg['tasks']}

def test_yolo_mode_disables_range_and_preserves_fire_growth():
    cfg,m=fixture();cfg['yolo_discovery']=True
    m.time=100
    m.pose(0,cfg['tasks'][0]['work_positions'][0],0,0)
    m.advance(1)
    assert not m.jobs
    assert m.discover(0,'yolo',0)
    assert m.jobs['0']['seconds']==30+101*.6
    assert not m.discover(0,'yolo',0)
    assert m.events[-1]['source']=='yolo'

def test_yolo_unseen_tasks_prevent_false_completion():
    cfg,m=fixture();cfg['yolo_discovery']=True
    m.surveyed=set(range(len(cfg['survey'])))
    m.advance(1)
    assert m.phase=='RUNNING'
