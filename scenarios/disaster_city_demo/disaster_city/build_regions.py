"""Build the fixed demo city with hand-authored inspection stops and hidden tasks."""
import json, math, shutil
import numpy as np
from PIL import Image
from scipy.ndimage import label
from pathlib import Path
from .grid import CityGrid


def build():
    root=Path(__file__).resolve().parent
    src=root/'profiles/junyong_10_damage'; dst=root/'profiles/junyong_10_regions'
    dst.mkdir(exist_ok=True)
    for name in ('city.wbt','city.pgm','city.yaml'): shutil.copy2(src/name,dst/name)
    # Keep a private sensor ground truth. Public prior contains permanent structures only.
    shutil.copy2(src/'city.pgm',dst/'truth.pgm');shutil.copy2(src/'city.yaml',dst/'truth.yaml')
    image=np.array(Image.open(src/'city.pgm'));components,_=label(image<200)
    # Fixed buildings, map boundary, utility cabinet and hydrant (normal facilities).
    seeds=[[-15,-14],[-10,12],[8,12],[13,6],[-10,6],[-13,-9],[-5,-8],[10,-6],[10,-11],[5.85,4.8],[-3.88,4.48]]
    keep={int(components[min(599,max(0,int((15-y)/.05))),min(599,max(0,int((x+15)/.05)))]) for x,y in seeds}
    keep.discard(0)
    image[(image<200)&~np.isin(components,list(keep))]=255
    Image.fromarray(image).save(dst/'city.pgm')
    cfg=json.loads((src/'scenario.json').read_text()); grid=CityGrid(dst/'city.pgm')
    layout=json.loads((dst/'survey_layout.json').read_text())
    truth=CityGrid(dst/'truth.pgm')
    sites=[]; regions=[]
    for region_id, points in enumerate(layout['regions']):
        row,col=divmod(region_id,3)
        xmin,ymin=-15+col*10,-15+row*10
        indices=[]
        for p in points:
            assert xmin <= p[0] < xmin+10 and ymin <= p[1] < ymin+10, p
            assert truth.free.getpixel(truth.cell(p))>200, ('occupied inspection stop',p)
            assert math.isfinite(truth.distance(cfg['starts'][0],p)), ('unreachable inspection stop',p)
            indices.append(len(sites));sites.append(p)
        regions.append(dict(id=region_id,name=f'Zone {region_id+1}',
                            bounds=[xmin,ymin,xmin+10,ymin+10],sites=indices))
    cfg.update(tasks_known=False,regional_exploration=True,regions=regions,survey=sites,
               discovery_radius=.8,task_detection_radius=3.,minimum_explorers=2,
               decision_period_s=2.,perception_radius=3.,prior_excludes_incidents=True,scenario_name='junyong_10_region_exploration',horizon_s=3600)
    radii={'fire':.9,'power_box':.65,'hydrant':.65,'small_debris':.7,'large_debris':1.,'fallen_tree':1.1,'cordon':.8}
    for task in cfg['tasks']: task['work_zone_radius']=radii[task['kind']]
    for task in cfg['tasks']:
        task['vision_radius_m']={'fire':1.4,'cordon':3.8,'large_debris':2.2,'fallen_tree':1.7}.get(task['kind'],.75)
        if task['kind']=='small_debris':
            task['vision_targets']=[[-9.65,-5.52],[-7.56,-3.07],[-9.65,-.70],[-9.12,-3.07]]
    # Offline validation for this fixed demo. Runtime task state remains hidden.
    for task in cfg['tasks']:
        assert any(math.dist(s,p)<=cfg['task_detection_radius'] and truth.visible(s,p)
                   for s in sites for p in task['work_positions']),task['kind']
    (dst/'scenario.json').write_text(json.dumps(cfg,indent=2)+'\n')
    print(f'{len(sites)} inspection points, {len(regions)} regions; city geometry unchanged')

if __name__=='__main__':build()
