import json, math, subprocess
from pathlib import Path
import yaml
root=Path(__file__).resolve().parent
def ros(cmd):
    return subprocess.check_output(['docker','exec','open_manipulator','bash','-ic',cmd],text=True,timeout=12)
def read(topic):
    raw=ros('timeout 7 ros2 topic echo '+topic+' --once');return next(yaml.safe_load_all(raw[raw.index('header:'):]))
names=['joint1','joint2','joint3','joint4','joint5','gripper_joint_1']
def measured():
    m=read('/joint_states')
    d=dict(zip(m['name'],m['position']))
    return [math.degrees(d[n]) for n in names]
if 'Publisher count: 0' not in ros('ros2 topic info /leader/joint_trajectory'):raise SystemExit('command source already active')
m=read('/dynamixel_hardware_interface/dxl_state')
if set(m['id'])!=set(range(11,17)) or m['comm_state'] or any(m['dxl_hw_state']):raise SystemExit('check motor state')
# This installed driver publishes false when its torque-state cache lacks an entry.
# Check the activation result and verify motion against fresh joint feedback.
torque=subprocess.check_output(['docker','exec','-i','open_manipulator','bash','-ic','python3 -'],input=(root.parent/'Task55_plus018000/read_torque.py').read_text(),text=True,timeout=25)
if 'Torque Enable [1, 1, 1, 1, 1, 1]' not in torque:raise SystemExit('torque check failed')
q=measured()
g=json.loads((root/'start_pose.json').read_text())['degrees']
g[2]=min(g[2],1091*360/4096)
# The demonstrations recorded joint1 one turn below the live encoder reading.
# Command the nearest equivalent heading without changing the training coordinates.
g[0] = q[0] + math.remainder(g[0]-q[0],360)
if not all(map(math.isfinite,q+g)):
    raise SystemExit('invalid joint position')
def move_and_check(q, g):
    if not all(math.isfinite(a) and abs(a-b)<100 for a,b in zip(q,g)):raise SystemExit(f'check initial travel: {q} -> {g}')
    print('from',q,'to',g,flush=True)
    dur=max(2,1.5*max(abs(a-b) for a,b in zip(q,g))/12)
    pts=[]
    for i in range(1,41):
        u=i/40
        sec,ns=divmod(round(u*dur*1e9),10**9)
        pts.append(dict(positions=[math.radians(a+(b-a)*u*u*(3-2*u)) for a,b in zip(q,g)],time_from_start=dict(sec=sec,nanosec=ns)))
    for pt in pts:
        pt['positions'][2]=min(pt['positions'][2],math.radians(1091*360/4096))
    helper=(Path.home()/'omx_models/FT79_031000/ft69_timed_action.py').read_text()
    res=subprocess.run(['docker','exec','-i','open_manipulator','bash','-ic','exec python3 -u -c "$1"','home',helper],input=json.dumps(dict(names=names,points=pts))+'\n',text=True,stdout=subprocess.PIPE,check=True,timeout=dur+20)
    print(res.stdout,flush=True)
    reply=next(json.loads(line) for line in reversed(res.stdout.splitlines()) if line.startswith('{') and '"status"' in line)
    q=measured();print('measured',q,flush=True)
    if reply['status']!=4 or reply['code']!=0 or max(abs(a-b) for a,b in zip(q,g))>5:raise SystemExit('home tracking failed')
    return q

# Retract while facing the current direction before rotating the base.
if max(abs(x-y) for x,y in zip(q,[0,-106.9,96.7,-55.4,0,40]))>3:raise SystemExit(str(q))
fold = [q[0], *g[1:]]
segments = max(1, math.ceil(max(abs(a-b) for a,b in zip(q,fold))/75))
start = q.copy()
for i in range(1,segments+1):
    way = [a+(b-a)*i/segments for a,b in zip(start,fold)]
    q = move_and_check(q,way)
q = move_and_check(q,g)
print('DOOR HOME OK',flush=True)
