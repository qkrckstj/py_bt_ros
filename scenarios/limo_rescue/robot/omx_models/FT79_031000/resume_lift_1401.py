"""Fixed doll pick. Adapted from task222 episode_index 15, angles in degrees."""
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
SPEED = 12.0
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


HOME = [-3.38,-101.8,HI[2],-5.49,1.12,40.74]
# Commands sampled from measured demonstration and leader data. Never loop a grasp.
PICK = [-1.8,51.9,-39.6,15.1,3.4]
RELEASE = [186,-22.1,43.2,23.9,4.4]
OPEN, HOLD = 39.4, 21.0

# Only for the measured stop during lift, 2026-12-16 14:01:16.
STOP_POSE = [-2.37,52.21,-31.73,15.47,3.34,22.24]
def require_grasp(q):
    bounded(q)
    if distance(q, STOP_POSE)>1.0:
        print(f'WARN grasp pose deviation (no error limit): {q}',flush=True)

def tracking_issue(names, errors):
    if len(names)!=6 or set(names)!=set(NAMES) or len(errors)!=6:
        return 'missing or invalid tracking data'
    for joint,rad in zip(names,errors):
        deg=math.degrees(rad)
        if not math.isfinite(deg):
            return f'{joint} invalid tracking error {deg}'
    return None

def phases():
    return [
        ('approach', [[-6.2,-38.8,46.9,-7.7,-1.2,OPEN],
                      [-5.9,4,9,-1.5,-1.1,OPEN],[-2.2,24.3,-12.2,7.3,-1.1,OPEN],
                      [-1.9,37,-22.3,15.2,-1.1,OPEN],PICK+[OPEN]]),
        ('close', [PICK+[HOLD]]),
        ('lift', [[-2,34.5,-25.9,14.7,3.3,HOLD],[-1.9,-8.6,9.1,14.4,3.4,HOLD],
                  [-1.6,-51.9,48.2,9.1,2.8,HOLD],[0.1,-83.7,73,7.4,2.7,HOLD],
                  [6.4,-101.9,91.2,-5.2,2.8,HOLD]]),
        ('turn', [[185.7,-101.9,91.2,-5.2,2.8,HOLD]]),
        ('place', [[185.7,-101.9,91.2,17.8,3.9,HOLD],
                   [189.6,-80.3,82.3,19.5,4,HOLD],[189.7,-44.7,59,20.7,4.2,HOLD],
                   RELEASE+[HOLD]]),
        ('open', [RELEASE+[OPEN]])]


def require_home(q):
    if distance(q,HOME)>5:
        print(f'WARN FT79 HOME deviation {distance(q,HOME):.2f} deg (no error limit)',flush=True)


def trajectory(steps, phase):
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
        speed = 4.0 if phase == 'lift' and not points else SPEED
        duration = max(0.25, 1.5*distance(a,b)/speed)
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

    def check(a,b):
        out = subprocess.run([*command,*map(str,a+b),'--check-line'],
                             capture_output=True,text=True,timeout=30)
        if out.returncode or 'FIRE_LINE_OK' not in out.stdout.splitlines():
            raise RuntimeError(f'No checked straight path {a} -> {b}: {out.stderr[-240:]}')
    return check


def run(kind, resume, plan_only):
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
    node = rclpy.create_node('fixed_doll_pick')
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
                    raise RuntimeError(tracking_error)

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

    last_log=0
    def check_tracking(feedback):
        nonlocal tracking_error,last_log
        error = feedback.feedback.error.positions
        if not tracking_error:
            tracking_error = tracking_issue(feedback.feedback.joint_names, error)
            if tracking_error or time.monotonic()-last_log>0.25:
                last_log=time.monotonic()
                print('TRACK',name,'deg',dict(zip(feedback.feedback.joint_names,[round(math.degrees(e),2) for e in error])),flush=True)
            if tracking_error:
                print('STOP',tracking_error,flush=True)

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
        sequence = phases()
        if resume:
            require_grasp(start)
            sequence = sequence[2:]
            for phase, targets in sequence:
                if phase in ('lift','turn','place'):
                    for q in targets:
                        q[-1] = start[-1]
            print('RESUME from measured grasp',start,flush=True)
        else:
            require_home(start)
        check = make_planner()
        previous = bounded(start,2)
        batches = []
        for name,goals in sequence:
            steps=[previous]
            for q in goals:
                bounded(q)
                if not 0 <= q[-1] <= 43: raise ValueError('jaw limit')
                check(steps[-1],q)
                steps.append(q)
            pts=trajectory(steps,name)
            print('PLAN',name,round(pts[-1][0]/1e9,2),'s',goals[-1],flush=True)
            batches.append((name,previous,goals,pts))
            previous=goals[-1]
        if plan_only:
            print('PLAN OK (no motion)')
            return

        def confirm(word,message):
            print(message,word,flush=True)
            spin_until(lambda: select.select([sys.stdin],[],[],0)[0],90)
            if sys.stdin.readline().strip()!=word:
                raise RuntimeError('operator stopped')
        for name,previous,goals,pts in batches:
            if name=='approach':
                confirm('START','인형 위치와 주변, 그리퍼가 비었는지 확인 후')
            elif name=='close':
                confirm('GRIP','두 손가락 사이에 인형이 있고 상자에 닿지 않으면')
            elif name=='lift':
                confirm('HOLD','인형을 잡고 있고 팔·상자·케이블에 걸림이 없으면')
            elif name=='turn':
                confirm('TURN','인형이 들렸고 회전 경로와 케이블이 비었으면')
            elif name=='open':
                confirm('OPEN','통 위에 도착했고 놓아도 되면')
            actual=sample()
            print('BEFORE',name,actual,flush=True)
            if name=='lift':
                require_grasp(actual)
                if resume and distance(actual,start)>1:
                    print('WARN grasp changed during planning; error limit disabled',flush=True)
            if distance(actual,previous)>5:
                print(f'WARN position drift {distance(actual,previous):.2f} deg (no error limit)',flush=True)
            if name=='approach':
                require_home(actual)
                if distance(actual,start)>1: print('WARN moved since planning; error limit disabled',flush=True)
            if name in ('close','open'):
                # Hold the measured arm pose throughout jaw motion.
                target=bounded(actual,2)[:5]+[goals[-1][-1]]
                check(bounded(actual,2),target)
                pts=trajectory([bounded(actual,2),target],name)
            else:
                target=goals[-1]
                check(bounded(actual,2),goals[0])
                pts=trajectory([bounded(actual,2)]+goals,name)
            if distance(sample(),actual)>1: print('WARN arm moved during checks; error limit disabled',flush=True)
            if select.select([sys.stdin],[],[],0)[0]: raise RuntimeError('unexpected input or disconnect')
            request=Follow.Goal()
            request.trajectory.joint_names=NAMES
            # -1 erases the controller's default error tolerances for this goal.
            request.path_tolerance=[JointTolerance(name=joint,position=-1.0,
                velocity=-1.0,acceleration=-1.0) for joint in NAMES]
            request.goal_tolerance=[JointTolerance(name=joint,position=-1.0,
                velocity=-1.0,acceleration=-1.0) for joint in NAMES]
            request.goal_time_tolerance.sec=1
            for ns,q in pts:
                pt=JointTrajectoryPoint(positions=list(map(math.radians,q)))
                pt.time_from_start.sec,pt.time_from_start.nanosec=divmod(ns,10**9)
                request.trajectory.points.append(pt)
            print('GO',name,target,flush=True)
            sent=arm.send_goal_async(request,feedback_callback=check_tracking)
            spin_until(sent.done,4)
            handle=sent.result()
            if not handle.accepted: raise RuntimeError('OMX rejected goal')
            result=handle.get_result_async()
            spin_until(result.done,pts[-1][0]/1e9+5,monitor=True)
            reply=result.result()
            if tracking_error or reply.status!=4 or reply.result.error_code!=0:
                raise RuntimeError(f'OMX failed {reply.status} {reply.result.error_string}')
            handle=None
            actual=sample()
            print('AFTER',name,actual,flush=True)
            if distance(actual,target)>5: print(f'WARN final position error {distance(actual,target):.2f} deg (no error limit)',flush=True)
        print('DOLL MOTION COMPLETE')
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
    parser.set_defaults(resume_grip=True)
    args = parser.parse_args()
    if args.live == args.plan_only: parser.error('choose --live or --plan-only')
    code = Path(__file__).read_text()
    if args.live and not sys.stdin.isatty():
        parser.error('interactive terminal required')
    child = subprocess.Popen(['docker','exec','-i','open_manipulator','bash','-ic',
                        'exec python3 -u -c "$1" "$2" "$3" "$4"', 'omx-doll',code,
                        'FT79',json.dumps(args.resume_grip),str(int(args.plan_only))], stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE,text=True,bufsize=1)
    try:
        for line in child.stdout:
            print(line,end='',flush=True)
            if not args.plan_only and line.strip().split()[-1:] in (['START'],['GRIP'],['HOLD'],['TURN'],['OPEN']):
                ready=select.select([sys.stdin],[],[],85)[0]
                if not ready: raise SystemExit('confirmation timeout')
                child.stdin.write(sys.stdin.readline() or 'STOP\n')
                child.stdin.flush()
        sys.exit(child.wait())
    finally:
        child.stdin.close()


if __name__ == '__main__':
    if sys.argv[0] == '-c':
        signal.signal(signal.SIGTERM,signal.default_int_handler)
        run(sys.argv[1],json.loads(sys.argv[2]),bool(int(sys.argv[3])))
    else:
        main()
