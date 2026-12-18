"""Nav2 approach followed by low-speed feedback docking."""
import argparse
import json
import fcntl
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import select
import nav_session

import yaml

ROOT = Path(__file__).resolve().parent


sys.path.insert(0,str(ROOT))
import precision

XY_LIMIT = 0.03


PoseUnavailable = precision.PoseUnavailable


class WallGap(PoseUnavailable):
    """Temporary loss of wall updates, with the original owner unchanged."""


def recover_approach(navigate, cancel, recover, limit=3):
    for attempt in range(limit + 1):
        try:
            return navigate()
        except PoseUnavailable as exc:
            print(f'위치 갱신 중단. Nav2 목표 취소 요청 ({exc})', flush=True)
            cancel()
            if attempt == limit:
                raise RuntimeError('외벽 복구 재출발 횟수 초과') from exc
            print('목표 취소 확인. 정지 및 외벽 위치 복구 대기', flush=True)
            if recover() <= XY_LIMIT:
                return
            print(f'외벽 복구 확인. 현재 위치에서 경로 재생성 {attempt+1}/{limit}', flush=True)


class DollWall:
    """After initial lock, use accepted wall timestamps, not the shared 450 ms counter."""
    def __init__(self):
        self.bad_since = None
        self.last = None

    def current(self):
        return self.bad_since is None

    def update(self, stamp, now, tick):
        if stamp is not None and 0 <= now-stamp <= 1. and (
                self.last is None or stamp > self.last):
            self.last = stamp
            self.bad_since = None
        if stamp is not None and stamp == self.last and 0 <= now-stamp <= 1. and self.current():
            return True
        if self.bad_since is None:
            self.bad_since = tick
            print('인형 외벽 갱신 지연 | 라이다·오도메트리로 위치 보정 중', flush=True)
        if tick-self.bad_since >= 10.:
            raise RuntimeError('인형 외벽 갱신 10초 연속 지연')
        return False


class DockRecovery:
    def __init__(self, recover, *, reset_on_success=False):
        self.reset_on_success = reset_on_success
        self.recover = recover
        self.attempts = 0

    def __call__(self, exc):
        if self.attempts >= 3:
            raise RuntimeError('정밀 보정 복구 횟수 초과') from exc
        self.attempts += 1
        print(f'정밀 보정 정지. 위치 복구 대기 {self.attempts}/3 ({exc})',flush=True)
        self.recover()
        if self.reset_on_success:
            self.attempts = 0
        print('정지 및 외벽 복구 확인. 현재 위치에서 정밀 보정 재계산',flush=True)

    def read(self, fn):
        while True:
            try:
                return fn()
            except PoseUnavailable as exc:
                self(exc)


def stable_wall(sample, pump, timeout=10., clock=time.monotonic, *, max_gap=.45):
    deadline = clock() + timeout
    first = last = None
    count = 0
    while clock() < deadline:
        pump()
        try:
            stamp, pose, distance = sample()
        except PoseUnavailable:
            first = last = None
            count = 0
            continue
        if last == stamp:
            continue
        if last is None or not 0 < stamp - last <= max_gap:
            first, count = pose, 0
        if (math.hypot(pose[0]-first[0], pose[1]-first[1]) > .025 or
                abs(precision.wrap(pose[2]-first[2])) > math.radians(2)):
            first, count = pose, 0
        last = stamp
        count += 1
        if count >= 4:
            return distance
    raise RuntimeError('정지 또는 외벽 위치 복구 시간 초과. 이동 중단')


def wait_initial_tf(read, pump, timeout=10., clock=time.monotonic):
    deadline=clock()+timeout
    last='수신 대기'
    announced=False
    while clock()<deadline:
        pump()
        try:
            read()
            return
        except PoseUnavailable as exc:
            last=str(exc)
            if not announced:
                print('출발 전 map → base_link 위치 수신 대기',flush=True)
                announced=True
    raise RuntimeError(f'출발 취소. {timeout:g}초 내 최신 위치를 받지 못했습니다. {last}')


def errors(saved, x, y, yaw_deg):
    distance = math.hypot(saved['x'] - x, saved['y'] - y)
    delta = math.remainder(saved['yaw_deg'] - yaw_deg, 360.0)
    if not math.isfinite(distance) or not math.isfinite(delta):
        raise RuntimeError('위치 추정값이 유효하지 않습니다.')
    return distance, delta


def run_stages(settled_errors, navigate, stop_server, dock):
    distance,_ = settled_errors()
    if distance>XY_LIMIT:
        print('1단계 | Nav2 접근',flush=True)
        navigate()
        distance,_=settled_errors()
    if distance>.06:
        raise RuntimeError('접근 지점 오차 6cm 초과')
    stop_server()
    print('2단계 | 차체 저속 정밀 제어',flush=True)
    dock()


def interrupt(*_):
    raise KeyboardInterrupt


def load_start(folder):
    import hashlib
    data=yaml.safe_load((folder/'waypoints.yaml').read_text())
    if (data['frame_id']!='map' or data['robot_frame']!='base_link' or
            data['map_image_sha256']!=hashlib.sha256((folder/'map.pgm').read_bytes()).hexdigest()):
        raise ValueError('출발선 지도 또는 기준 좌표계 불일치')
    start=data['waypoints']['start']
    values=[start[key] for key in ('x_m','y_m','yaw_deg')]
    if not all(type(v) in (int,float) and math.isfinite(v) for v in values):
        raise ValueError('출발선 좌표 오류')
    return dict(x=values[0],y=values[1],yaw_deg=values[2],frame_id='map')


def docking_tolerance(target, work):
    if not work:
        return precision.XY, precision.YAW
    if target == 'candle2':
        return .05, precision.WORK_TOLERANCE[1]
    return precision.WORK_TOLERANCE


def load_target(target):
    filename = {'default':'goal.yaml','candle2':'candle2_work.yaml','doll':'doll_wall_reference.yaml'}[target]
    saved = yaml.safe_load((ROOT / filename).read_text())
    for key in ('x', 'y', 'yaw_deg'):
        if type(saved.get(key)) not in (int, float) or not math.isfinite(saved[key]):
            raise ValueError(f'invalid goal.{key}')
    if saved.get('frame_id', 'map') != 'map':
        raise ValueError('saved goal must use the map frame')
    print(f"저장 목표 X={saved['x']:.4f} m  Y={saved['y']:.4f} m  yaw={saved['yaw_deg']:.2f}°", flush=True)
    work = 'exterior_scan' in saved or 'right_outer_wall' in saved
    stage = precision.staging(saved)
    return saved, work, stage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--check', '--plan', action='store_true', help='show the saved goal only')
    modes.add_argument('--measure', action='store_true')
    modes.add_argument('--live', action='store_true')
    parser.add_argument('--from-door', action='store_true', help='compatibility option; uses existing map TF')
    parser.add_argument('--target',choices=('default','candle2','doll'),default='default')
    parser.add_argument('--search',metavar='BT_RUN')
    parser.add_argument('--bt-doll', action='store_true', help='BT 인형 이동용 외벽 위치 추정')
    parser.add_argument('--bt-candle2', action='store_true', help='BT 초 2번 고정 이동')
    parser.add_argument('--bt-session',action='store_true',help=argparse.SUPPRESS)
    parser.add_argument('--after-doll',action='store_true',help=argparse.SUPPRESS)
    parser.add_argument('--bt-return',action='store_true',help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.after_doll and not args.bt_return:
        parser.error('--after-doll requires --bt-return')
    if args.bt_return and (not args.live or args.target!='default' or args.search or args.bt_session):
        parser.error('복귀 전용 실행 옵션 오류')
    if args.bt_candle2 and (not args.live or args.target!='candle2' or args.search):
        parser.error('--bt-candle2 requires --target candle2 --live')
    if args.bt_doll and (not args.live or args.target != 'doll' or args.search):
        parser.error('--bt-doll requires --target doll --live')
    guarded = bool(args.bt_return or args.search or args.bt_doll or args.bt_candle2)
    if args.search and (args.target!='default' or not args.live):
        parser.error('탐사는 로컬 BT 세션에서만 실행')
    if args.bt_session and (not (args.bt_candle2 or args.bt_doll) or sys.stdin.isatty()):
        parser.error('BT 세션은 초 2번 또는 인형 이동에서 시작하는 파이프 연결 전용입니다.')
    isolated = args.bt_session or args.bt_return
    if args.bt_return:
        saved = stage = load_start(Path.home()/'maps/stops_1213')
        work = False
    else:
        saved, work, stage = load_target(args.target)
    if not (args.live or args.measure):
        xy, yaw = docking_tolerance(args.target, work)
        limits = f'{100*xy:g}cm, ±{math.degrees(yaw):g}°'
        print(f'Nav2 목표 12cm 전 접근 → 정밀 제어 {limits}. 주행 명령 없음.')
        return 0

    exterior = precision.Exterior(Path.home()/'maps/stops_1213',saved['map_sha256']) if work else None
    wall_log = None
    from localization_mode import WALL, STATE, select_mode
    managed=False
    if STATE.exists():
        state=json.loads(STATE.read_text())
        pid=state.get('pid')
        if pid and Path(f'/proc/{pid}/cmdline').exists():
            managed=b'/navdoor/start_map_tf.py' in Path(f'/proc/{pid}/cmdline').read_bytes()
    if args.bt_return and not managed:
        raise RuntimeError('출발선 복귀용 위치 추정 프로세스 없음')
    if (args.bt_doll or args.bt_candle2) and (not work or not managed):
        raise RuntimeError('BT 작업 위치 이동에 외벽 추정과 작업 위치 기준 데이터 필요')
    if work and not (args.live and managed):
        logs=list(ROOT.glob('exterior.*/wall.log'))
        if not logs:
            raise RuntimeError('외곽벽 위치 추정을 먼저 실행하세요.')
        wall_log=max(logs,key=lambda f:f.stat().st_mtime)
    # Share the existing BT client lock; never run two navigation clients together.
    domain = str(int(os.getenv('ROS_DOMAIN_ID', '0')))
    cache = Path.home() / '.cache/door_bt'
    cache.mkdir(parents=True, exist_ok=True)
    lock = (cache / ('nav-' + domain + '.sock.client')).open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise RuntimeError('문 열기 BT 또는 다른 저장 위치 이동이 실행 중입니다.')

    import rclpy
    from action_msgs.msg import GoalStatus
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('saved_pose_nav2_goal')
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    watch = None
    if args.search:
        from fire_search import Watch, select_on_route
        from std_msgs.msg import String
        watch=Watch(args.search)
        node.create_subscription(String,'/door_view/fire',watch.receive,1)
    scan = odom = None
    def laser(msg):
        nonlocal scan
        scan=msg
    node.create_subscription(LaserScan,'/scan',laser,qos_profile_sensor_data)
    tf = Buffer()
    listener = TransformListener(tf, node)
    stationary_since = None
    odom_stamp = None

    def odometry(msg):
        nonlocal stationary_since, odom_stamp, odom
        odom=msg
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if odom_stamp is None or not 0 < stamp - odom_stamp < 0.3:
            stationary_since = None
        odom_stamp = stamp
        twist = msg.twist.twist
        if math.hypot(twist.linear.x, twist.linear.y) < 0.01 and abs(twist.angular.z) < 0.03:
            if stationary_since is None:
                stationary_since = stamp
        else:
            stationary_since = None

    node.create_subscription(Odometry, '/odom', odometry, qos_profile_sensor_data)
    state = node.create_client(GetState, '/bt_navigator/get_state')
    process = None
    own_map = None
    handle = None
    sent = result = None
    pending_goals=[]
    stack_owner=None
    log = None

    def wait(future, timeout=None):
        deadline = None if timeout is None else time.monotonic() + timeout
        while not future.done():
            if process is not None and process.poll() is not None:
                raise RuntimeError(f'Nav2가 종료됐습니다. 로그: {log.name}')
            if deadline is not None and time.monotonic() > deadline:
                raise RuntimeError('Nav2 응답 시간 초과')
            rclpy.spin_once(node, timeout_sec=0.1)
        return future.result()

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def fresh_transform():
        try:
            pose = tf.lookup_transform('map', 'base_link', Time())
        except TransformException as exc:
            raise PoseUnavailable(f'map → base_link 위치 확인 실패: {exc}') from exc
        stamp = Time.from_msg(pose.header.stamp).nanoseconds * 1e-9
        if not -0.1 <= now() - stamp <= 0.5:
            raise PoseUnavailable('map → base_link 위치 정보가 오래됐습니다.')
        return pose

    doll_wall = None
    wall_stamp = None
    wall_token = None
    def read_pose(*, collecting=False):
        nonlocal wall_stamp
        pose = fresh_transform()
        p, q = pose.transform.translation, pose.transform.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        if args.target=='start':
            status=json.loads(STATE.read_text())
            if (status['mode']!='map' or status['pid']!=pid or status['token']!=wall_token
                    or not -.1<=time.time()-status['stamp']<.85):
                raise PoseUnavailable('출발선 복귀 중 지도 위치 추정 불일치')
        if wall_log:
            if managed:
                status=json.loads(STATE.read_text())
                if status['mode']!='wall' or status['pid']!=pid or (wall_token is not None and status.get('token') != wall_token):
                    raise RuntimeError('외벽 위치 추정 세션 변경')
                if doll_wall is None and not collecting and status['ready'] < 4:
                    raise WallGap(f"외벽 연속 수신 {status['ready']}/4")
            with wall_log.open('rb') as f:
                f.seek(max(0,os.fstat(f.fileno()).st_size-1024))
                lines=[line for line in f.readlines()[1:] if line.endswith(b'\n')]
            if doll_wall is not None:
                # start_map_tf publishes map -> odom using the latest accepted
                # correction and propagates base_link with fresh wheel odometry.
                stamp = float(lines[-1].split()[0]) if lines and status['ready'] else None
                if not doll_wall.update(stamp, time.time(), time.monotonic()):
                    wall_stamp = None
                    if collecting:
                        raise WallGap('새 인형 외벽 측정 대기')
                    if scan is None or odom is None or any(
                            not -.05 <= now()-Time.from_msg(m.header.stamp).nanoseconds*1e-9 < .30
                            for m in (scan,odom)):
                        raise PoseUnavailable('인형 위치 보정용 센서 갱신 지연')
                    exterior.check((p.x,p.y,yaw), precision.scan_points(scan))
                    return p.x,p.y,yaw
            if not lines:
                raise WallGap('외벽 위치 추정 대기 필요')
            ts,x,y,h,score=map(float,lines[-1].split())
            if doll_wall is None and time.time() - ts >= .85:
                raise WallGap('외벽 위치 갱신 지연')
            wall_stamp = ts
            if not ((doll_wall is not None or abs(ts-time.time())<.85) and score>=.76 and
                    math.hypot(x-p.x,y-p.y)<.09 and abs(precision.wrap(h-yaw))<.20):
                raise RuntimeError('외벽 위치 추정이 오래되었거나 TF 불일치')
        return p.x,p.y,yaw

    def pose_at(frame_s):
        # Both front camera and controller run on the same host monotonic clock.
        stamp=node.get_clock().now().nanoseconds-int((time.monotonic()-frame_s)*1e9)
        try:
            t=tf.lookup_transform('map','base_link',Time(nanoseconds=stamp)).transform
        except TransformException:
            return None
        p,q=t.translation,t.rotation
        return p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

    def map_errors():
        x,y,h=read_pose()
        return errors(stage,x,y,math.degrees(h))

    def settled_errors():
        # Require new, stationary odometry after the previous action ended.
        started = now()
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if (stationary_since is not None and -0.1 <= now() - odom_stamp < 0.3
                    and odom_stamp - max(started, stationary_since) >= 0.6):
                return map_errors()
        raise RuntimeError('정지 상태를 확인할 수 없습니다. /odom을 확인하세요.')

    def check_return_motion(cmd, clearance=precision.clear):
        if scan is None or not -.05 <= now()-Time.from_msg(scan.header.stamp).nanoseconds*1e-9 < .30:
            raise RuntimeError('출발선 복귀 중 라이다 갱신 지연')
        clearance(precision.scan_points(scan),cmd.linear.x,cmd.angular.z)

    def execute(action, goal, timeout, approach=False, survey_since=None):
        nonlocal sent, handle, result
        # Same NavigateToPose action and BT XML permit preemption in place.
        sent = action.send_goal_async(goal)
        pending_goals.append((sent,None))
        handle = wait(sent, timeout=10)
        if handle is None or not handle.accepted:
            raise RuntimeError('Nav2가 목표를 거절했습니다.')
        result = handle.get_result_async()
        pending_goals[-1]=(sent,result)
        if isolated:
            with nav_session.velocity_bridge(node,check_return_motion if args.target=='start' else None):
                return monitor(timeout, approach, survey_since)
        return monitor(timeout, approach, survey_since)

    def monitor(timeout, approach, survey_since):
        deadline = time.monotonic() + timeout
        report_at = 0.0
        reached = False
        while not result.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            if result.done():
                break
            if time.monotonic() >= deadline:
                raise RuntimeError('Nav2 동작 시간 초과')
            distance, delta = map_errors()
            if time.monotonic() >= report_at:
                print(f'map 위치 오차 {distance*100:.1f}cm, 방향 오차 {delta:+.1f}°', flush=True)
                report_at = time.monotonic() + 1
            # An already running Nav2 may still require yaw. End its goal
            # at the XY boundary and wait for cancellation before direct docking.
            if watch:
                watch.fresh()
            if survey_since is not None:
                number=watch.target(survey_since,pose_at)
                if number is not None:
                    return number
            if approach and distance <= XY_LIMIT:
                reply = wait(handle.cancel_goal_async(), timeout=5)
                reached = any(bytes(item.goal_id.uuid) == bytes(handle.goal_id.uuid)
                              for item in reply.goals_canceling)
                break
        outcome = wait(result, timeout=5)
        if outcome.status == GoalStatus.STATUS_SUCCEEDED:
            return None
        if reached and outcome.status == GoalStatus.STATUS_CANCELED:
            return None
        detail = f' 로그: {log.name}' if log else ''
        raise RuntimeError(f'Nav2 동작 실패 status={outcome.status}.' + detail)

    def navigate(survey_since=None):
        goal = NavigateToPose.Goal()
        goal.behavior_tree = str(ROOT/'approach_only.xml')
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(stage['x'])
        goal.pose.pose.position.y = float(stage['y'])
        half = math.radians(saved['yaw_deg']) / 2
        goal.pose.pose.orientation.z = math.sin(half)
        goal.pose.pose.orientation.w = math.cos(half)
        return execute(client, goal, 180, approach=True, survey_since=survey_since)

    def stop_server():
        nonlocal process, log, own_map, stack_owner
        if process is not None:
            nav_session.shutdown_group(process)
            process = None
        if log is not None:
            log.close()
            log = None
        if stack_owner is not None:
            stack_owner.close()
            stack_owner=None

    def end_approach():
        if not isolated:
            stop_server()

    def dock_settled():
        return dock_recovery.read(settled_errors) if dock_recovery else settled_errors()

    def dock():
        try:
            dock_settled()
            tolerance = docking_tolerance(args.target, work)
            precision.align(node,saved,read_pose,lambda:scan,lambda:odom,now,exterior,
                            guard=False,recover=dock_recovery,tolerance=tolerance,
                            wall_current=doll_wall.current if doll_wall is not None else None)
        except precision.ClearanceBlocked:
            if args.target != 'doll':
                raise
            # align() sends zero velocity and releases its publisher in finally.
            # End this leg without claiming that the alignment target was reached.
            print('인형 정밀 이동 종료: 공간 부족. 목표 도착 판정 생략.',flush=True)
            print('SAVED_STOP doll clearance',flush=True)

    def cancel_for_gap():
        if result is None or handle is None:
            raise RuntimeError('취소할 Nav2 목표 없음')
        if not result.done():
            wait(handle.cancel_goal_async(), timeout=5)
        outcome = wait(result, timeout=5)
        if outcome.status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED):
            raise RuntimeError(f'Nav2 취소 확인 실패 status={outcome.status}')

    def recover_wall():
        started = now()
        def sample():
            if (stationary_since is None or not -.1 <= now()-odom_stamp < .3
                    or odom_stamp - max(started, stationary_since) < .6):
                raise WallGap('정지 대기')
            pose = read_pose(collecting=True)
            if (not 0 <= time.time()-wall_stamp < (1. if doll_wall else .45) or scan is None or
                    not -.05 <= now()-Time.from_msg(scan.header.stamp).nanoseconds*1e-9 < .30):
                raise WallGap('최신 외벽 측정 대기')
            points = precision.scan_points(scan)
            exterior.check(pose, points)
            precision.clear(points, 0., 0.)
            return wall_stamp, pose, math.hypot(stage['x']-pose[0], stage['y']-pose[1])
        stable_wall(sample, lambda: rclpy.spin_once(node, timeout_sec=.05), max_gap=1. if doll_wall else .45)
        return map_errors()[0]

    def start_nav(start_only=False):
        def start():
            nonlocal process, log, own_map, stack_owner
            if process is not None:
                print(f'일반 Nav2 재사용 PID {process.pid}',flush=True)
                return
            until=time.monotonic()+5
            while True:
                names={name for name,ns in node.get_node_names_and_namespaces() if ns=='/'}
                if 'bt_navigator' not in names and not state.service_is_ready():
                    break
                if not guarded:
                    return
                if time.monotonic()>until:
                    raise RuntimeError('기존 Nav2가 실행 중입니다. 중복 기동 중단')
                rclpy.spin_once(node,timeout_sec=.1)
            if node.count_publishers('/cmd_vel'):
                raise RuntimeError('다른 주행 발행기가 있어 기동 중단')
            if own_map is None:
                own_map = "map_server" not in names or node.count_publishers("/map")==0
            elif own_map and node.count_publishers("/map"):
                raise RuntimeError("다른 지도 발행기 감지. 중복 실행 중단")
            stack_owner=nav_session.stack_lock()
            log=tempfile.NamedTemporaryFile(prefix='saved-pose-nav2-',suffix='.log',delete=False)
            process=subprocess.Popen([
                'ros2','launch',str(ROOT/'nav_goal.launch.py'),
                'params_file:='+str(ROOT/('search_nav2.yaml' if guarded else 'nav2_params.yaml')),
                'isolate_velocity:='+('true' if isolated else 'false'),
                'start_map_server:='+('true' if own_map else 'false'),
            ],stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            print(f'일반 Nav2 PID {process.pid} 로그 {log.name}',flush=True)

        def verify():
            nav_session.check_stack(node,client,process,isolated)

        print('Nav2 준비 대기. 지도와 외벽 위치 추정 사용. 라이다 장애물 반영 OFF.',flush=True)
        if isolated and nav_session.managed():
            # Only the manager owns the launch process. Do not terminate it on BT exit.
            warm=nav_session.warm_pid()
            if not warm:
                raise RuntimeError('일반 Nav2 준비 전입니다. NAV_PAIR_READY 확인 필요')
            verify()
            if nav_session.warm_pid()!=warm:
                raise RuntimeError('일반 Nav2 세션 변경')
            print(f'일반 Nav2 재사용 PID {warm}',flush=True)
        else:
            nav_session.prepare(start,verify,stop_server,retries=2 if guarded else 0)
        if not start_only:
            if managed and work and not watch and args.target in ('doll', 'candle2'):
                try:
                    distance = map_errors()[0]
                except PoseUnavailable:
                    print('출발 전 외벽 복구 대기', flush=True)
                    distance = recover_wall()
                if distance > XY_LIMIT:
                    recover_approach(navigate, cancel_for_gap, recover_wall)
            else:
                navigate()

    def search():
        nonlocal stage,saved,exterior
        def pump():
            rclpy.spin_once(node,timeout_sec=.05)
        def point(x,y,heading):
            return dict(x=float(x),y=float(y),yaw_deg=float(heading))

        print('방 입구 도착. 전방 카메라 탐사 시작',flush=True)
        destinations={}
        for i in (1,2):
            dest=yaml.safe_load((ROOT/f'candle{i}_work.yaml').read_text())
            if (dest.get('frame_id')!='map' or dest['map_sha256']!=saved['map_sha256']
                    or not all(math.isfinite(dest[k]) for k in ('x','y','yaw_deg'))):
                raise RuntimeError(f'초 {i}번 작업 좌표 오류')
            destinations[i]=dest
        exterior=precision.Exterior(Path.home()/'maps/stops_1213',saved['map_sha256'])
        start_nav(start_only=True)
        settled_errors()
        since=time.monotonic()
        while not watch.frames or watch.frames[-1][0]<since:
            if time.monotonic()-since>5:
                raise RuntimeError('전방 YOLO 입력 대기 초과')
            pump()

        def travel(wp,started):
            nonlocal stage
            stage=wp
            return navigate(started)

        route=(point(*saved['via'],saved['yaw_deg']),saved)
        number=select_on_route(watch,pose_at,travel,route,since)
        print(f'초 {number}번 감지. 작업 위치로 목표 전환',flush=True)
        saved=destinations[number]
        stage=precision.staging(saved)
        # No stationary check or cancel between detection and the new goal.
        navigate()
        if settled_errors()[0]>.06:
            raise RuntimeError('접근 지점 오차 6cm 초과')
        stop_server()
        dock()

    def return_home():
        nonlocal saved,stage,wall_log,wall_token,exterior,work
        home=load_start(Path.home()/'maps/stops_1213')
        print(f"출발선 복귀 X={home['x']:.4f} m Y={home['y']:.4f} m yaw={home['yaw_deg']:.3f}°",flush=True)
        if node.count_publishers('/cmd_vel'):
            raise RuntimeError('복귀 전 다른 주행 발행기 감지')
        wall_log=exterior=None
        work=False
        saved=stage=home
        settled_errors()
        if args.bt_session or args.after_doll:
            import return_odom
            from entry_wall import compose, inverse, near
            anchor=read_pose()
            goal=yaml.safe_load((ROOT/'doll_wall_reference.yaml').read_text())
            expected=(goal['x'],goal['y'],math.radians(goal['yaw_deg']))
            if goal.get('frame_id')!='map' or not near(anchor,expected,.25,15):
                raise RuntimeError('인형 작업 위치와 현재 위치 불일치. 후진 중단')
            def connected():
                return ((process is None or process.poll() is None) and
                        (not args.bt_session or not select.select([sys.stdin],[],[],0)[0]))
            def check_departure(cmd):
                check_return_motion(cmd,return_odom.check_clearance)
            plan=return_odom.depart(node,lambda:odom,now,check_departure,connected)
            settled_errors()
            _,end=return_odom.observation(odom,now())
            plan.verify(end)
            before=compose(anchor,compose(inverse(plan.origin),end))
            print('좌회전 완료. 새 지도 관측 4회 확인 대기',flush=True)
        else:
            before=read_pose()
        select_mode('map')
        wall_token=json.loads(STATE.read_text())['token']
        args.target='start'
        distance,_=settled_errors()
        after=read_pose()
        if math.dist(before[:2],after[:2])>.15 or abs(precision.wrap(before[2]-after[2]))>math.radians(12):
            raise RuntimeError('지도 전환 시 위치가 크게 변경되어 복귀 중단')
        if distance>XY_LIMIT:
            start_nav(start_only=True)
            settled_errors()
            navigate()
        if settled_errors()[0]>.05:
            raise RuntimeError('출발선 접근 오차 5cm 초과')
        precision.align(node,home,read_pose,lambda:scan,lambda:odom,now,guard=True,heading_only=True)
        d,angle=settled_errors()
        if d>.05 or abs(angle)>2:
            raise RuntimeError(f'복귀 최종 오차 {100*d:.1f}cm {angle:+.1f}°')
        print(f'출발선 복귀 완료 {100*d:.1f}cm {angle:+.1f}°',flush=True)

    dock_recovery = None
    def leg():
        nonlocal wall_log, wall_token, dock_recovery, doll_wall
        doll_wall = DollWall() if managed and work and args.target == 'doll' and args.live else None
        dock_recovery = (DockRecovery(recover_wall, reset_on_success=doll_wall is not None) if managed and work and
                         args.target in ('candle2','doll') and args.live else None)
        wait_initial_tf(fresh_transform, lambda: rclpy.spin_once(node,timeout_sec=.05))
        settled_errors()
        if args.measure:
            if scan is None or not -.05 <= now()-Time.from_msg(scan.header.stamp).nanoseconds*1e-9 < .30:
                raise RuntimeError('라이다 갱신 중단')
            p=read_pose()
            cloud=precision.scan_points(scan)
            if exterior:
                exterior.check(p,cloud)
            p=precision.refine(saved,p,cloud,precision.reference(saved))
            e=precision.errors(saved,p)
            print(f'무동작 측정 X={p[0]:.4f}, Y={p[1]:.4f}, yaw={math.degrees(p[2]):.2f}°, 오차 {100*e[0]:.2f}cm, {math.degrees(e[2]):+.2f}°')
            return 0
        if watch:
            session=json.loads((cache/'view.json').read_text())
            if (session['run']!=args.search or session['preview'] or session['state']!='running'
                    or session['pid']!=os.getppid()):
                raise RuntimeError('활성 BT 세션 불일치')
        if watch or args.bt_candle2:
            # Wait for the last door velocity bridge to release its publisher.
            until=time.monotonic()+20
            while node.count_publishers('/cmd_vel') and time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.05)
        if node.count_publishers('/cmd_vel'):
            raise RuntimeError('다른 주행 발행기가 있어 출발 중단')
        if watch or work:
            if managed:
                select_mode('wall', doll=doll_wall is not None)
                wall_log=WALL
                wall_token=json.loads(STATE.read_text()).get("token")
                try:
                    settled_errors()
                except PoseUnavailable:
                    if watch or args.target not in ('doll', 'candle2'):
                        raise
                    recover_wall()
            elif watch:
                raise RuntimeError('입구 외벽 전환 불가. 지도 추정 프로그램 확인 필요')
        if watch:
            search()
        elif precision.errors(saved,dock_recovery.read(read_pose) if dock_recovery else read_pose())[0]<=.16:
            dock()
        else:
            run_stages(dock_settled,start_nav,end_approach,dock)
        return 0

    try:
        if args.bt_return:
            wait_initial_tf(fresh_transform, lambda: rclpy.spin_once(node,timeout_sec=.05))
            return_home()
            return 0
        leg()
        if isolated:
            targets = ('doll','start') if args.bt_doll else ('candle2','doll','start')
            for target in targets:
                print('SAVED_DONE '+target,flush=True)
                while not select.select([sys.stdin],[],[],0)[0]:
                    rclpy.spin_once(node,timeout_sec=.1)
                command=sys.stdin.readline()
                if not command:
                    break
                if target=='doll' and command=='START\n':
                    return_home()
                    continue
                if command!='DOLL\n' or target!='candle2':
                    raise RuntimeError('BT 단계 순서 오류')
                args.target='doll'
                args.bt_candle2=False
                args.bt_doll=True
                saved,work,stage=load_target('doll')
                if not work:
                    raise RuntimeError('인형 외벽 기준 없음')
                exterior=precision.Exterior(Path.home()/'maps/stops_1213',saved['map_sha256'])
                wall_log=wall_token=None
                leg()
        return 0
    finally:
        # Cover both goals if preemption is rejected or interrupted.
        for request,completion in reversed(pending_goals):
            if completion is not None and completion.done():
                continue
            try:
                accepted=wait(request,timeout=3)
                if accepted is not None and accepted.accepted and accepted.status not in (4,5,6):
                    wait(accepted.cancel_goal_async(),timeout=5)
                    wait(accepted.get_result_async(),timeout=5)
            except Exception as exc:
                print(f'Nav2 취소 확인 실패: {exc}',file=sys.stderr)
        stop_server()
        if log is not None:
            log.close()
        listener.unregister()
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()
        lock.close()


if __name__ == '__main__':
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (ValueError, RuntimeError, OSError) as exc:
        sys.exit(str(exc))
