"""Separate 20 m known-task city; robot dimensions remain unchanged."""
import json,re,math
from pathlib import Path
from PIL import Image
import yaml
from .grid import CityGrid

def build():
 root=Path(__file__).parent;src=root/'profiles/junyong_10_regions';dst=root/'profiles/mr20_known';dst.mkdir(exist_ok=True)
 factor=2/3;num=r'[-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?'
 def scaled(m):return m[1]+' '.join(f'{float(v)*factor:.7g}' for v in m[2].split())
 text=(src/'city.wbt').read_text()
 # The imported six pads are visual decorations, not the current fleet spawns.
 while match:=re.search(r'\bDEF START_(?:ROBOT|NORTH|SOUTH)_\d+ Pose\s*\{',text):
  end,depth=match.end(),1
  while depth:depth+=(text[end]=='{')-(text[end]=='}');end+=1
  text=text[:match.start()]+text[end:]
 text=text.replace('# Six pads serve as both departure and charging positions.','# Departure positions are configured in scenario.json.')
 text=re.sub(r'(\b(?:translation|position|size)\s+)('+num+r'\s+'+num+r'\s+'+num+r')',scaled,text)
 text=re.sub(r'(\b(?:radius|height|bottomRadius)\s+)('+num+')',scaled,text)
 text=re.sub(r'(\bCoordinate\s*\{\s*point\s*\[)([^\]]+)',lambda m:m[1]+re.sub(num,lambda n:f'{float(n[0])*factor:.7g}',m[2]),text)
 # Only external mesh vertices lack explicit Coordinate values.
 text=text.replace('scale 1.45 1.45 1.45','scale .9666666667 .9666666667 .9666666667')
 text=text.replace('30 x 30 m','20 x 20 m')
 (dst/'city.wbt').write_text(text)
 for name in ('city','truth'):
  Image.open(src/(name+'.pgm')).resize((400,400),Image.Resampling.NEAREST).save(dst/(name+'.pgm'))
  meta=yaml.safe_load((src/(name+'.yaml')).read_text());meta.update(image=name+'.pgm',resolution=.05,origin=[-10.,-10.,0.])
  (dst/(name+'.yaml')).write_text(yaml.safe_dump(meta))
 cfg=json.loads((src/'scenario.json').read_text())
 def xy(p):return [round(v*factor,5) for v in p]
 for key in ('starts','queue_positions'):cfg[key]=[xy(p) for p in cfg[key]]
 cfg['charge_xy']=xy(cfg['charge_xy'])
 for t in cfg['tasks']:
  t['xy']=xy(t['xy'])
  for key in ('work_positions','detection_points','vision_targets'):
   if key in t:t[key]=[xy(p) for p in t[key]]
  if 'vision_radius_m' in t:t['vision_radius_m']*=factor
 cfg.update(tasks_known=True,regional_exploration=False,yolo_discovery=False,survey=[],regions=[])
 cfg['starts']=[[-9.5,-9.5]]+[[x,y] for y in [-9.2,-8.3,-7.4] for x in [-1.,0.,1.]]
 cfg['initial_battery'][0]=100
 cfg['robot_goal_bounds']={'0':[-10.,-10.,-5.,-5.]}
 cfg['physical_robot_index']=0;cfg['scenario_name']='mr20_known_bounded'
 for t in cfg['tasks']:t['eligible_robots']=list(range(1,len(cfg['starts'])))
 cfg['tasks'].append(dict(kind='MR INSPECTION',xy=[-8.5,-9.3],minimum=1,maximum=1,seconds=12.,
                         work_positions=[[-8.5,-9.3]],eligible_robots=[0],mr_area=True))
 cfg['tasks'].append(dict(kind='MR SMALL DEBRIS',xy=[-5.5,-6.5],minimum=1,maximum=1,seconds=25.,
                         work_positions=[[-5.5,-6.5]],eligible_robots=[0],mr_area=True))
 cfg['tasks'].append(dict(kind='MR HYDRANT REPAIR',xy=[-6.5,-9.3],minimum=2,maximum=2,seconds=35.,
                         work_positions=[[-7.,-9.3],[-6.,-9.3]],eligible_robots=[0,1],mr_area=True))
 (dst/'scenario.json').write_text(json.dumps(cfg,indent=2))
 (dst/'mixed_reality.json').write_text(json.dumps(dict(city_bounds=[-10,-10,10,10],physical_size_m=[5,5],coordinate_scale=1,physical_robot='robot1',physical_motion_enabled=True,physical_start_confirmed=True,region_status='bounded',physical_bounds=[-10.,-10.,-5.,-5.],display_anchor=[-9.5,-9.5,math.pi/2],local_bounds=[-.5,-4.5,4.5,.5]),indent=2))
 grid=CityGrid(dst/'truth.pgm');checks=[]
 for kind,points in [('starts',cfg['starts']),('charger',[cfg['charge_xy']])]+[(t['kind'],t['work_positions']) for t in cfg['tasks']]:
  checks.append(dict(kind=kind,points=len(points),reachable=sum(math.isfinite(grid.distance(cfg['charge_xy'],p)) for p in points)))
 (dst/'clearance_check.json').write_text(json.dumps(checks,indent=2));print(json.dumps(checks))
if __name__=='__main__':build()
