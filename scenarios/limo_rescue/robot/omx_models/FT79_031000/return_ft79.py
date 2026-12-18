"""FT79 HOME. Fold at current heading before turning."""
import argparse
import json
import math
from pathlib import Path
import select
import signal
import subprocess
import sys
import time

NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
SPEED = 72.0
TICK = 360 / 4096
LO = [-360, -1217*TICK, -1023*TICK, -2047*TICK, -2047*TICK, -360]
HI = [360, 1080*TICK, 1091*TICK, 2046*TICK, 2046*TICK, 360]
def distance(a, b):
    return max(abs(x-y) for x,y in zip(a,b,strict=True))


def bounded(q, margin=0):
    if len(q) != 6 or not all(math.isfinite(x) and lo-margin <= x <= hi+margin
                               for x,lo,hi in zip(q,LO,HI)):
        raise ValueError(f'OMX motor range: {q}')
    return [min(hi,max(lo,x)) for x,lo,hi in zip(q,LO,HI)]


def home_goal(start):
    # fixed requires the unwrapped HOME heading, not +356.62 degrees.
    base = -3.38
    if not LO[0] <= start[0] <= HI[0]:
        raise ValueError('joint1 outside motor limits')
    if start[0] < base:
        if base-start[0] > 0.5:
            raise RuntimeError('오른쪽 회전으로 HOME 도달 불가. 왼쪽 회전 없이 중단')
        base = start[0]  # already aligned within encoder tolerance
    return bounded([base,-101.8,HI[2],-5.49,1.12,40.74])


def route(kind, start, target, planner):
    folded = [start[0],*target[1:]]
    steps = [start]
    for goal in [folded,target]:
        if distance(steps[-1],goal) < 1e-6:
            continue
        for point in planner(steps[-1],goal):
            bounded(point)
            if distance(steps[-1],point)>70.001:
                raise RuntimeError('invalid OMX planner segment')
            if goal is folded and abs(point[0]-start[0])>1e-4:
                raise RuntimeError('cannot fold without turning')
            if goal is target and (distance(point[1:],target[1:])>1e-4 or
                not min(steps[-1][0],goal[0])-1e-5<=point[0]<=max(steps[-1][0],goal[0])+1e-5):
                raise RuntimeError('unexpected turn path')
            if distance(steps[-1],point)>1e-6:
                steps.append(point)
        if distance(steps[-1],goal)>1e-5:
            raise RuntimeError('OMX path incomplete')
    return steps


def trajectory(steps):
    # Merge collinear subdivisions only. Keep every validated bend in joint space.
    knots = []
    for q in steps:
        if len(knots) >= 2:
            a,b = knots[-2:]
            d = distance(a,q)
            if d and distance(b,[x+(y-x)*distance(a,b)/d for x,y in zip(a,q)]) < 1e-6:
                knots.pop()
        knots.append(q)
    elapsed = 0
    points = []
    for a,b in zip(knots,knots[1:]):
        duration = max(0.25, 1.5*distance(a,b)/SPEED)
        n = max(10, math.ceil(duration*30))
        for i in range(1,n+1):
            t = i/n
            f = t*t*(3-2*t)
            q = bounded([x+(y-x)*f for x,y in zip(a,b)],1e-7)
            points.append((round((elapsed+t*duration)*1e9),q))
        elapsed += duration
    return points


def make_planner():
    from ament_index_python.packages import get_package_share_directory as share
    command = ['/workspace/omx_fire_home/fire_return_v1',
               share('open_manipulator_description')+'/urdf/omx_f/omx_f.urdf',
               share('open_manipulator_moveit_config')+'/config/omx_f/omx_f.srdf']

    def plan(a,b):
        output = subprocess.check_output([*command,*map(str,a+b)],text=True,timeout=30)
        return [list(map(float,line.split()[1:])) for line in output.splitlines()
                if line.startswith('FIRE_STAGE ')]
    return plan


def run(kind, goal, plan_only):
    import rclpy
    from control_msgs.action import FollowJointTrajectory as Follow
    from control_msgs.msg import JointTolerance
    from dynamixel_interfaces.msg import DynamixelState
    from dynamixel_interfaces.srv import GetDataFromDxl
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectoryPoint

    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('door_bt_pose')
    state = {}
    prefix = '/dynamixel_hardware_interface/'
    for cls,topic in [(JointState,'/joint_states'), (DynamixelState,prefix+'dxl_state')]:
        node.create_subscription(cls,topic,lambda m,k=cls: state.update({k:(time.monotonic(),m)}),
                                 qos_profile_sensor_data)
    arm = ActionClient(node,Follow,'/arm_controller/follow_joint_trajectory')
    get = node.create_client(GetDataFromDxl,prefix+'get_dxl_data')
    handle = None
    tracking_error = False

    def spin_until(test,timeout,monitor=False):
        end = time.monotonic()+timeout
        while not test():
            if time.monotonic()>end:
                raise RuntimeError('OMX feedback or controller timeout')
            if monitor and select.select([sys.stdin],[],[],0)[0]:
                raise RuntimeError('BT disconnected')
            rclpy.spin_once(node,timeout_sec=0.03)
            if monitor:
                measured()
                if tracking_error:
                    raise RuntimeError('OMX tracking feedback contains non-finite values')

    def measured():
        now = time.monotonic()
        if any(now-state[k][0] > 0.6 for k in (JointState,DynamixelState)):
            raise RuntimeError('stale OMX state')
        m = state[DynamixelState][1]
        if set(m.id)!=set(range(11,17)) or m.comm_state or any(m.dxl_hw_state):
            raise RuntimeError('OMX hardware status error')
        if node.count_publishers('/leader/joint_trajectory'):
            raise RuntimeError('competing leader publisher')
        joint = state[JointState][1]
        age = node.get_clock().now().nanoseconds*1e-9 - joint.header.stamp.sec - joint.header.stamp.nanosec*1e-9
        if not -0.1 <= age < 0.6:
            raise RuntimeError('stale joint feedback')
        angles = dict(zip(joint.name,joint.position))
        return [math.degrees(angles[name]) for name in NAMES]

    def sample():
        after = time.monotonic()
        spin_until(lambda: all(state.get(k,(-1,))[0]>after for k in (JointState,DynamixelState)),4)
        q = measured()
        bounded(q,2)
        return q

    def check_tracking(feedback):
        nonlocal tracking_error
        error = feedback.feedback.error.positions
        # Finite tracking errors no longer abort the motion at five degrees.
        if any(not math.isfinite(x) for x in error):
            tracking_error = True

    try:
        if not arm.wait_for_server(timeout_sec=6) or not get.wait_for_service(timeout_sec=6):
            raise RuntimeError('OMX controller unavailable')
        for motor in range(11,17):
            for attempt in range(3):
                future = get.call_async(GetDataFromDxl.Request(id=motor,item_name='Torque Enable',timeout_sec=2.0))
                spin_until(future.done,3)
                reply = future.result()
                if reply.result:
                    break
                time.sleep(.1)
            if not reply.result or reply.item_data != 1:
                raise RuntimeError(f'check torque ID {motor}: {reply}')
        start = sample()
        q0 = bounded(start,2)
        goal = home_goal(start)
        delta = goal[0]-q0[0]
        direction = '오른쪽' if delta<0 else '회전 없음'
        print(f'FT79 팔 접기 후 joint1 {q0[0]:.2f}° → {goal[0]:.2f}° ({direction} {abs(delta):.2f}°)',flush=True)
        planner = make_planner()
        if distance(start,q0)>1e-6:
            planner(start,q0)
        steps = route(kind,q0,goal,planner)
        points = trajectory(steps)
        last = start[0]
        for _, point in points:
            if point[0] > last + 1e-7:
                raise RuntimeError('joint1 left motion rejected')
            last = point[0]
        # At an encoder stop, command the in-range boundary first.
        if distance(start,q0)>1e-6:
            extra = round(max(0.2, distance(start,q0)/SPEED)*1e9)
            points = [(extra,q0)]+[(ns+extra,q) for ns,q in points]
        duration = points[-1][0]/1e9 if points else 0
        print(f'OMX {kind} {SPEED:g} deg/s, {len(points)} points, {duration:.2f}s',flush=True)
        request = Follow.Goal()
        request.trajectory.joint_names = NAMES
        # -1 erases the controller's default error tolerances for this goal.
        request.path_tolerance = [JointTolerance(name=joint,position=-1.0,
            velocity=-1.0,acceleration=-1.0) for joint in NAMES]
        request.goal_tolerance = [JointTolerance(name=joint,position=-1.0,
            velocity=-1.0,acceleration=-1.0) for joint in NAMES]
        request.goal_time_tolerance.sec = 1
        for ns,q in points:
            pt = JointTrajectoryPoint(positions=list(map(math.radians,q)))
            pt.time_from_start.sec,pt.time_from_start.nanosec = divmod(ns,10**9)
            request.trajectory.points.append(pt)
        if not plan_only and distance(sample(),start)>1:
            print('WARN arm moved during planning; error limit disabled',flush=True)
        if plan_only:
            print('PLAN OK (no motion)')
            return
        if select.select([sys.stdin],[],[],0)[0]:
            raise RuntimeError('BT disconnected before pose')
        if points:
            sent = arm.send_goal_async(request,feedback_callback=check_tracking)
            spin_until(sent.done,4)
            handle = sent.result()
            if not handle.accepted:
                raise RuntimeError('OMX trajectory rejected')
            result = handle.get_result_async()
            spin_until(result.done,duration+5,monitor=True)
            reply = result.result()
            if tracking_error or reply.status!=4 or reply.result.error_code!=0:
                raise RuntimeError(f'OMX failed {reply.status} {reply.result.error_string}')
            handle = None
        if distance(sample(),goal)>5:
            print('WARN OMX final pose outside 5 deg (no error limit)',flush=True)
        print('HOME OK',flush=True)
    finally:
        try:
            if handle is not None and handle.accepted:
                cancel = handle.cancel_goal_async()
                spin_until(cancel.done,3)
        finally:
            node.destroy_node()
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--live',action='store_true')
    parser.add_argument('--plan-only',action='store_true')
    args = parser.parse_args()
    if args.live == args.plan_only: parser.error('choose --live or --plan-only')
    code = Path(__file__).read_text()
    # Keep a private pipe open so controller monitoring detects launcher exit
    # without requiring a terminal or reading operator input.
    child = subprocess.Popen(['docker','exec','-i','open_manipulator','bash','-ic',
                        'exec python3 -u -c "$1" "$2" "$3" "$4"', 'omx-bt',code,
                        'FT79','null',str(int(args.plan_only))], stdin=subprocess.PIPE)
    try:
        sys.exit(child.wait())
    finally:
        child.stdin.close()


if __name__ == '__main__':
    if sys.argv[0] == '-c':
        signal.signal(signal.SIGTERM,signal.default_int_handler)
        run(sys.argv[1],json.loads(sys.argv[2]),bool(int(sys.argv[3])))
    else:
        main()
