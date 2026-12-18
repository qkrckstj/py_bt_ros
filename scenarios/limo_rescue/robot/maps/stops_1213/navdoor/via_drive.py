"""Single Nav2 FollowPath trial. No manipulator interface."""
import time,os,math,yaml,rclpy
from pathlib import Path
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically,GetParameters
from nav2_msgs.action import FollowPath
from geometry_msgs.msg import PoseStamped
path=[]
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

def pose():
    with open('via.log','rb') as f:
        f.seek(max(0,os.fstat(f.fileno()).st_size-1024))
        ts,x,y,t,score=map(float,next(l.split() for l in reversed(f.readlines()) if l.endswith(b"\n") and len(l.split())==5))
    if not 0<=time.time()-ts<.95:raise ValueError('laser transform expired')
    return x,y,t
def call(typ,s,request):
    c=node.create_client(typ,'/controller_server/'+s)
    if not c.wait_for_service(timeout_sec=5):raise RuntimeError(s)
    f=c.call_async(request);rclpy.spin_until_future_complete(node,f,timeout_sec=5)
    return f.result()
def setp(values):
    result=call(SetParametersAtomically,'set_parameters_atomically',SetParametersAtomically.Request(parameters=[Parameter(k,value=v).to_parameter_msg() for k,v in values.items()]))
    if not result.result.successful:raise RuntimeError(result.result.reason)
def getp():
    return dict(zip(params,[v.double_value for v in call(GetParameters,'get_parameters',GetParameters.Request(names=list(params))).values]))
params={'general_goal_checker.xy_goal_tolerance':.007,'general_goal_checker.yaw_goal_tolerance':.013,'FollowPath.lookahead_dist':.105,'FollowPath.approach_velocity_scaling_dist':.23,'FollowPath.min_approach_linear_velocity':.022,'FollowPath.desired_linear_vel':.105,'FollowPath.rotate_to_heading_angular_vel':.085}
def trial():
    client=ActionClient(node,FollowPath,'follow_path')
    if not client.wait_for_server(timeout_sec=6):raise RuntimeError('no controller')
    initial=pose()
    print('initial',initial)
    x,y,t=initial
    a,b=1.8229-x,2.3036-y
    direction=math.atan2(b,a)
    if math.dist((x,y),(2.1746,1.6685))>.115 or abs(t-direction)>.35:raise ValueError('entry mismatch')
    path.extend([(x+a*j/50,y+b*j/50,math.degrees(direction) if j<50 else 100.042) for j in range(51)])
    goal=FollowPath.Goal();goal.controller_id='FollowPath';goal.goal_checker_id='general_goal_checker'
    goal.path.header.frame_id='map';goal.path.header.stamp=node.get_clock().now().to_msg()
    for x,y,t in path:
        p=PoseStamped();p.header=goal.path.header;p.pose.position.x=x;p.pose.position.y=y
        p.pose.orientation.z=math.sin(math.radians(t)/2);p.pose.orientation.w=math.cos(math.radians(t)/2)
        goal.path.poses.append(p)
    f=client.send_goal_async(goal);rclpy.spin_until_future_complete(node,f,timeout_sec=5)
    h=f.result()
    if not h.accepted:raise RuntimeError('rejected')
    done=h.get_result_async();start=time.monotonic();last=None
    try:
        while not done.done():
            rclpy.spin_once(node,timeout_sec=.05)
            now=pose()
            if last!=now:print('tracking',now);last=now
            if time.monotonic()-start>42 or min(math.dist(now[:2],p[:2]) for p in path)>.085:raise RuntimeError('tracking deviation')
        print('status',done.result().status)
    finally:
        if not done.done():rclpy.spin_until_future_complete(node,h.cancel_goal_async(),timeout_sec=5)
    time.sleep(1.3);print('final',pose())
if __name__=='__main__':
    os.chdir(Path(__file__).resolve().parent)
    rclpy.init();node=rclpy.create_node('door_approach_once')
    params.update({'FollowPath.desired_linear_vel':.095,'FollowPath.lookahead_dist':.16,'general_goal_checker.xy_goal_tolerance':.018,'general_goal_checker.yaw_goal_tolerance':.035,'FollowPath.rotate_to_heading_angular_vel':.16})
    old=getp()
    print(old)
    try:
        setp(params)
        trial()
    finally:setp(old)
