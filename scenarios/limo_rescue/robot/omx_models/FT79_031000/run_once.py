from pathlib import Path
import sys
sys.path.append(str(Path.home()/"miniconda3/envs/dl_env/lib/python3.10/site-packages"))
import numpy._core.multiarray
base=Path.home()/'omx_models/omx_doll_act_100000/run_trial.py'
setup=base.read_text().split('q, rgb, _ = observe()')[0]
setup=setup.replace('omx_models/omx_doll_act_100000/pretrained_model','omx_models/FT79_031000/pretrained_model').replace('Task_12_인형 잡기_MCAP_lerobot_v30','task222_doll_in_camera_69ep_lerobot_v30')
exec(compile(setup,str(base),'exec'))
from collections import deque
from itertools import count
from datetime import datetime
import sys
folder=Path('/tmp')/('task222_ft79_'+datetime.now().strftime('%H%M%S'));folder.mkdir();print('images',folder,flush=True)
def sample(after):
    w=websocket.create_connection(url,timeout=4)
    history=deque(maxlen=180)
    img=None
    try:
        for t in (state,camera):send(w,op='subscribe',topic=t,queue_length=1,throttle_rate=20 if t==state else 80)
        end=time.monotonic()+6
        while time.monotonic()<end:
            e=json.loads(w.recv())
            if e.get('op')!='publish':continue
            m=e['msg'];s=m['header']['stamp'];ts=s['sec']+s['nanosec']/1e9
            if ts<after:continue
            if e['topic']==state:
                d=dict(zip(m['name'],m['position']));history.append((ts,np.array([d[n] for n in names])))
            else:img=(ts,m)
            if img is None or not history:continue
            tc,pic=img;tj,q=min(history,key=lambda h:abs(h[0]-tc))
            if abs(tj-tc)>.06 or not 0<=time.time()-tc<1.8:continue
            if np.max(np.abs(np.rad2deg(history[-1][1] - q)))>2.0:continue
            im=Image.open(io.BytesIO(base64.b64decode(pic['data']))).convert('RGB')
            if im.size!=(640,480) or not np.isfinite(q).all():raise ValueError('invalid observation')
            return q,im,tc
        raise RuntimeError('no fresh synchronized observations')
    finally:w.close()
def plan(q,im):
    rgb=torch.from_numpy(np.array(im)).permute(2,0,1).float()/255
    with torch.inference_mode():
        a=post(policy.predict_action_chunk(pre({'observation.state':torch.tensor(q,dtype=torch.float32)[None],image_key:rgb[None]}))[0]).cpu().numpy()
    if a.shape!=(16,6) or not np.isfinite(a).all():raise ValueError('invalid model output')
    return a
# Limit the spacing of position commands through approach and jaw closure.
max_joint_speed = math.radians(12)
transport_base_speed = math.radians(18)

def pick_points(q, targets, previous, carrying):
    start = q
    if previous is not None:
        # Some controllers interpolate from the last goal rather than feedback.
        last_goal = np.deg2rad(previous)
        start = np.where(abs(targets[0] - q) >= abs(targets[0] - last_goal), q, last_goal)
    if not carrying:
        return trajectory_points(start, targets, lo, hi)

    points = []
    last_base = start[0]
    elapsed_ns = 0
    for target in targets:
        seconds = max(frame_seconds, abs(target[0] - last_base) / transport_base_speed, float(np.max(abs(target[1:] - start[1:]))) / max_joint_speed)
        start = target
        elapsed_ns += math.ceil(seconds * 1e9)
        sec, ns = divmod(elapsed_ns, 10**9)
        points.append(dict(positions=target.tolist(), time_from_start=dict(sec=sec, nanosec=ns)))
        last_base = target[0]
    return points, elapsed_ns / 1e9

def closure_complete(previous, measured):
    # A stuffed doll can hold the jaws partly open even after a full close command.
    return previous is not None and previous[-1] <= 5 and measured[-1] < 31

info=subprocess.check_output(['docker','exec','open_manipulator','bash','-ic','ros2 topic info /leader/joint_trajectory -v'],text=True)
if 'Publisher count: 0' not in info or 'Node name: arm_controller' not in info:raise SystemExit('conflicting command source')
plan(np.zeros(6),Image.new('RGB',(640,480)))
if "--preview" in sys.argv:
    q,im,ts=sample(time.time()); im.save("preflight.jpg")
    print("actual",np.rad2deg(q),"first prediction",np.rad2deg(plan(q,im)[0]))
    sys.exit(0)
after=time.time();closed=False;previous=None
carrying = False
client_source = Path(__file__).with_name('ft69_timed_action.py').read_text()
helper = subprocess.Popen(
    ['docker', 'exec', '-i', 'open_manipulator', 'bash', '-ic',
     'exec python3 -u -c "$1"', 'ft69_client', client_source],
    stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
try:
    if helper.stdout.readline().strip() != 'READY':
        raise RuntimeError('action client unavailable')
    q, _, _ = sample(time.time())
    base_offset = 2 * math.pi * round(q[0] / (2 * math.pi))
    q[0] -= base_offset
    if abs(math.degrees(q[0])+3.38)>8:
        raise SystemExit("base moved away from the aligned heading")
    def motor_points(points):
        for point in points:
            point["positions"][0] += base_offset
        return points
    if "--run-only" not in sys.argv:
        home_target = np.clip(np.deg2rad([-3.38,-101.8,96.87,-5.49,1.12,40.74]), lo, hi)
        print('home from/to', np.rad2deg(q).round(1),np.rad2deg(home_target).round(1), flush=True)
        # Use intermediate points so the controller receives a gradual approach from rest.
        distance = np.max(abs(home_target-q))
        duration = max(2.0, 1.5*distance/math.radians(8))
        excess = q-np.clip(q,motor_lo,motor_hi)
        # The measured folded elbow can sit above its legal command endpoint.
        if abs(excess[2]) > math.radians(3) or np.max(abs(np.delete(excess,2))) > math.radians(2):
            raise SystemExit('measured pose outside the supported start range')
        pts=[]
        for j in range(1,41):
            u=j/40
            goal=np.clip(q+(home_target-q)*(u*u*(3-2*u)),motor_lo,motor_hi)
            if np.any((goal<motor_lo-0.001)|(goal>motor_hi+0.001)):
                raise SystemExit('measured pose outside hardware command range; manual alignment required')
            sec, ns=divmod(round((1.0 + duration*u)*1e9),10**9)
            pts.append(dict(positions=goal.tolist(), time_from_start=dict(sec=sec,nanosec=ns)))
        helper.stdin.write(json.dumps(dict(names=names,points=motor_points(pts)))+'\n');helper.stdin.flush()
        reply=json.loads(helper.stdout.readline())
        if reply['status']!=4 or reply['code']!=0:raise SystemExit(str(reply))
        if "--home-only" in sys.argv:
            measured, _, _ = sample(time.time())
            measured[0] -= base_offset
            if np.max(abs(np.rad2deg(measured-home_target))) > 5:
                raise SystemExit("HOME position mismatch")
            print("HOME OK", np.rad2deg(measured).round(1), flush=True)
            sys.exit(0)
    after=time.time()
    for i in count():
        q,im,ts=sample(after);im.save(folder/f'{i:02d}.jpg')
        q[0] -= base_offset
        deg=np.rad2deg(q)
        if i==0 and max(abs(deg-np.array([-3.375283510405647, -101.79860799070595, 96.86539358815848, -5.491746422986609, 1.1170614874107891, 40.741557652284])))>5:raise SystemExit('start pose mismatch')
        if closed and deg[-1]>34 and previous[-1]>32:
            print('release observed',deg.round(1),flush=True);break
        carrying = carrying or closure_complete(previous, deg)
        a=plan(q,im);p=np.clip(a,lo,hi)
        points, duration = pick_points(q, p, previous, carrying)
        print('phase', 'transport' if carrying else 'approach and close', flush=True)
        print(i,'actual',deg.round(1),'first',np.rad2deg(a[0]).round(1),'last',np.rad2deg(p[-1]).round(1),'duration',round(duration,1),flush=True)
        if abs(np.rad2deg(p[0,:5]-q[:5])).max()>25 or time.time()-ts>2.5:raise SystemExit('unexpected first step or stale input')
        closed |= (deg[-1]<31 and previous is not None and previous[-1]<18)
        helper.stdin.write(json.dumps({'names': names, 'points': motor_points(points)}) + '\n')
        helper.stdin.flush()
        result = json.loads(helper.stdout.readline())
        print('tracking', result, flush=True)
        if result['status'] != 4 or result['code'] != 0:
            raise SystemExit('trajectory stopped by controller')
        previous = np.rad2deg(p[-1])
        time.sleep(.12)
        after = time.time()
except KeyboardInterrupt:
    subprocess.run(["docker","exec","open_manipulator","bash","-ic",
        "timeout 7 ros2 service call /arm_controller/follow_joint_trajectory/_action/cancel_goal action_msgs/srv/CancelGoal '{}'"], check=False)
    raise
finally:
    helper.stdin.close()
    helper.wait(timeout=6)
