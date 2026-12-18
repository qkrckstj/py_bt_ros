"""Single Nav2 FollowPath trial. No manipulator interface."""
import time,os,math,yaml,rclpy
from pathlib import Path
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically,GetParameters
from nav2_msgs.action import FollowPath
from geometry_msgs.msg import PoseStamped
from approach import path
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

def pose():
    with open('tf.log','rb') as f:
        f.seek(max(0,os.fstat(f.fileno()).st_size-1024))
        ts,x,y,t=map(float,f.readlines()[-1].split())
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
    if abs(initial[1]-.075)>.035 or abs(initial[2]+.17)>.12:raise ValueError('entry mismatch')
    d=yaml.safe_load(Path('../waypoints.yaml').read_text())['waypoints']['door']
    goal=FollowPath.Goal();goal.controller_id='FollowPath';goal.goal_checker_id='general_goal_checker'
    goal.path.header.frame_id='map';goal.path.header.stamp=node.get_clock().now().to_msg()
    for x,y,t in path([d['x_m'],d['y_m'],d['yaw_deg']],initial):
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
            if time.monotonic()-start>28 or abs(now[2])>.40 or now[0]>.012 or abs(now[1])>.125:raise RuntimeError('tracking deviation')
        print('status',done.result().status)
    finally:
        if not done.done():rclpy.spin_until_future_complete(node,h.cancel_goal_async(),timeout_sec=5)
    time.sleep(1.3);print('final',pose())
if __name__=='__main__':
    os.chdir(Path(__file__).resolve().parent)
    rclpy.init();node=rclpy.create_node('door_approach_once')
    old=getp();print('original',old)
    if min(old.values())<=0:raise RuntimeError('parameters unavailable')
    try:
        setp(params)
        if getp()!=params:raise RuntimeError('parameter check')
        trial()
    finally:
        setp(old);print('restored',getp()==old);rclpy.shutdown()
