from pathlib import Path
exec(Path('door_probe13.py').read_text().split('pump(2);verify()')[0])
from via_drive import FollowPath, PoseStamped, Parameter, SetParametersAtomically,GetParameters
import via_drive as v,threading
v.node=n
params={'FollowPath.use_rotate_to_heading':False,'FollowPath.allow_reversing':True,'FollowPath.desired_linear_vel':.022,'FollowPath.min_approach_linear_velocity':.016,'FollowPath.regulated_linear_scaling_min_speed':.016,'FollowPath.lookahead_dist':.075,'general_goal_checker.xy_goal_tolerance':.006,'general_goal_checker.yaw_goal_tolerance':.055}
def read():
 vals=v.call(GetParameters,'get_parameters',GetParameters.Request(names=list(params))).values
 if any(a.type not in [1,3] for a in vals):raise RuntimeError('missing parameters')
 return {k:a.bool_value if a.type==1 else a.double_value for k,a in zip(params,vals)}
client=ActionClient(n,FollowPath,'follow_path')
pump(2);verify()
old=read();print(old)
if not old.get('FollowPath.allow_reversing')==False or not client.server_is_ready():sys.exit('controller unavailable')
arm=None
def observe():
 global arm
 while True:
  arm=(time.monotonic(),np.array(measured()))
  time.sleep(.09)
def run():
 verify()
 p0=pose();a0,d0=panel()
 if not (2<a0<7 and .28<d0<.32):sys.exit('geometry')
 x,y,t=p0
 goal=FollowPath.Goal();goal.controller_id='FollowPath';goal.goal_checker_id='general_goal_checker'
 goal.path.header.frame_id='odom';goal.path.header.stamp=n.get_clock().now().to_msg()
 for i in range(21):
  u=i*.005/5.
  p=PoseStamped();p.header=goal.path.header
  p.pose.position.x=float(x-5*(math.sin(t)-math.sin(t-u)))
  p.pose.position.y=float(y+5*(math.cos(t)-math.cos(t-u)))
  p.pose.orientation.z=math.sin((t-u)/2);p.pose.orientation.w=math.cos((t-u)/2)
  goal.path.poses.append(p)
 if sys.argv[1:]!=['--once']:return
 f=client.send_goal_async(goal);rclpy.spin_until_future_complete(n,f,timeout_sec=3)
 h=f.result()
 if not h or not h.accepted:sys.exit('rejected')
 done=h.get_result_async();start=time.monotonic();prev=0
 try:
  while not done.done():
   pump(.04)
   now=time.monotonic()
   for m in [od[-1],sc[-1]]:
    if abs(time.time()-m.header.stamp.sec-m.header.stamp.nanosec*1e-9)>.36:sys.exit('stale')
   if not arm or now-arm[0]>.55 or np.max(abs(arm[1]-[-31.03,22.68,3.52,-55.2,-.09,6.5]))>2:sys.exit('arm')
   a,d=panel();dx,dy,r=pose()-p0
   s=-dx*math.cos(t)-dy*math.sin(t)
   opened=a0-a-math.degrees(r)
   if now-prev>.3:print(round(s,4),round(math.degrees(r),2),round(opened,2),round(d,4));prev=now
   if st[-1].error_code or st[-1].control_mode!=1 or s<-.002 or s>=.096 or abs(r)>.052 or now-start>8 or abs(d-d0)>.018 or (s>.025 and (opened<1 or abs(s-.4*math.radians(opened))>.027)):sys.exit('stopped at monitoring threshold')
  print('status',done.result().status)
 finally:
  if not done.done():rclpy.spin_until_future_complete(n,h.cancel_goal_async(),timeout_sec=3)
  pump(.9);print('final delta',pose()-p0,'panel',panel())
if sys.argv[1:]==['--once']:
 threading.Thread(target=observe,daemon=True).start()
 try:
  v.setp({"FollowPath.use_rotate_to_heading":False})
  v.setp(params)
  if read()!=params:sys.exit('parameter mismatch')
  run()
 finally:
  v.setp({"FollowPath.allow_reversing":False})
  v.setp(old);print('restored',read()==old)
else:run()
