"""Single Nav2 FollowPath trial. No manipulator interface."""
import time,os,math,yaml,rclpy
from pathlib import Path
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically,GetParameters
from nav2_msgs.action import FollowPath
from geometry_msgs.msg import PoseStamped
path=[(1.465, 0.884, 93.10420162779384), (1.4617059251797155, 0.9447408615841768, 90.41698765822899), (1.461625866276124, 0.9557410823605669, 90.3521040079154), (1.4615274929525037, 0.9717485834950881, 90.2733536554768), (1.4614334627747694, 0.9914574527441091, 90.19350198727476), (1.4613586224141486, 1.0136175378076409, 90.12381491047357), (1.4613075922490804, 1.0372318870314137, 90.0684947014072), (1.461278438294766, 1.0616191419326722, 90.02376993968795), (1.461268168252218, 1.0863743608092518, 89.97236405825049), (1.4612801843236274, 1.1112864890420435, 89.87311624353673), (1.4613354860116834, 1.1362585440485518, 89.64194087009454), (1.4614916742652821, 1.1612510955469308, 89.1242524569962), (1.4618738034624403, 1.1862499498114822, 88.0716872842964), (1.4627155081187735, 1.2112500000000002, 86.1533222639472), (1.464396464253924, 1.23625, 83.03288454001512), (1.4674515143938298, 1.2612500000000002, 78.53321324448532), (1.4725227317801313, 1.2862500000000003, 72.83534800486437), (1.4802446263534932, 1.3112500000000005, 66.55210511526646), (1.4910879129124328, 1.3362500000000002, 60.520562317169095), (1.5052203908397128, 1.3612500000000003, 55.432902037586366), (1.5224455557010963, 1.3862500000000004, 51.621146924948945), (1.5422452923938423, 1.4112500000000003, 49.104725942257595), (1.5638973626109582, 1.4362500000000005, 47.74374328549223), (1.5866107467318709, 1.4612500000000004, 47.368488401122484), (1.6096248136977565, 1.4862500000000005, 47.84518247531466), (1.632257531483646, 1.5112500000000002, 49.089255928806104), (1.653921417752154, 1.5362500000000003, 51.042771178480145), (1.6741351368939592, 1.5612500000000002, 53.633667256269916), (1.692544061302385, 1.5862500000000004, 56.726674305648835), (1.7089493360678758, 1.6112500000000003, 60.0915815743449), (1.7233298618755146, 1.6362500000000002, 63.409872845829504), (1.7358435416937883, 1.6612500000000001, 66.34156845270346), (1.7467961486453816, 1.6862500000000002, 68.64240319599608), (1.7565722042505898, 1.7112500000000004, 70.27799914458724), (1.7655343320496086, 1.73625, 71.45595506328478), (1.773920590326647, 1.7612500000000002, 72.5475593523278), (1.7817802513369014, 1.78625, 73.9317533925399), (1.7889811236574504, 1.8112500000000002, 75.83794856957509), (1.7952894807450486, 1.8362500000000004, 78.25701285805886), (1.8004862959825372, 1.8612500000000005, 80.95524414514105), (1.8044659277802437, 1.8862500000000004, 83.58405532767321), (1.8072771720107639, 1.9112500000000003, 85.83191202398532), (1.809099058484347, 1.9362500000000005, 87.5284716255466), (1.810178135553984, 1.9612500000000002, 88.6658485072466), (1.8107603741957785, 1.9862500000000003, 89.34397765943677), (1.8110466308757818, 2.0112500371666164, 89.7047338090567), (1.8111754510196618, 2.036247092192368, 89.87011846761311), (1.8112320917247564, 2.061233460401479, 89.92458150591364), (1.8112649371793572, 2.0861862900849446, 89.9091622889354), (1.8113043487471434, 2.111045069326703, 89.83625124351174), (1.8113747204577877, 2.1356681023550133, 89.70416201479014), (1.8114991308066515, 2.1597627924479275, 89.51370357680318), (1.8116946507854739, 2.1827985378557546, 89.27887803823461), (1.8119606979254836, 2.203935840825127, 89.0292996347938), (1.8122672496328578, 2.222028384275663, 88.80335260537223), (1.8125539117749272, 2.235751844299176, 81.32982206077612), (1.8229, 2.3036, 100.042)]
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

def pose():
    with open('inside.log','rb') as f:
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
    if math.dist(initial[:2],(1.46,1.03))>.08 or abs(initial[2]-1.57)>.28:raise ValueError('entry mismatch')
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
    trial()
