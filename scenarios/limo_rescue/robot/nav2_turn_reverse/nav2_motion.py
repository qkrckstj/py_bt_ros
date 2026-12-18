#!/usr/bin/env python3
"""Humble /door_nav2 behaviors and continuous fire-search FollowPath."""
import argparse
from contextlib import nullcontext
import door_drive
import json
import fcntl
import os
import math
from pathlib import Path
import signal
import select
import subprocess
import sys
import tempfile
import time


class ServiceResponseTimeout(RuntimeError):
    pass


def check_pose(pose):
    if (not isinstance(pose, dict)
            or not all(type(pose.get(k)) in (int, float) and math.isfinite(pose[k])
                       for k in ('x', 'y', 'yaw_deg'))):
        raise ValueError('map pose requires finite x, y, yaw_deg')


def right_corners(start, goal, offset):
    """Geometric right detour. No obstacle or costmap queries are performed."""
    yaw = math.radians(start['yaw_deg'])
    rx, ry = math.sin(yaw), -math.cos(yaw)
    heading = math.degrees(math.atan2(goal['y'] - start['y'], goal['x'] - start['x']))
    return [dict(x=start['x'] + offset*rx, y=start['y'] + offset*ry, yaw_deg=heading),
            dict(x=goal['x'] + offset*rx, y=goal['y'] + offset*ry,
                 yaw_deg=math.degrees(math.atan2(-ry, -rx)))]


def map_delta(start, goal):
    dx, dy = goal['x'] - start['x'], goal['y'] - start['y']
    return math.remainder(math.atan2(dy, dx) - math.radians(start['yaw_deg']), math.tau), math.hypot(dx, dy)


def door_detour(turn, forward, leg_m, speed, timeout):
    """Relative to the base after opening. Each action waits for success."""
    turn(-math.pi / 2)
    forward(leg_m, timeout=timeout, speed=speed)
    turn(math.pi / 2)
    forward(leg_m, timeout=timeout, speed=speed)
    turn(math.pi / 2)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='start Nav2, send no goals')
    parser.add_argument('--require-map', action='store_true', help='also check map -> base_link during --check')
    parser.add_argument('--warm-odom', action='store_true', help='prepare odom FollowPath at BT startup')
    parser.add_argument('--cmd-topic', default='/cmd_vel')
    parser.add_argument('--tf-topic', default='/tf')
    parser.add_argument('--tf-static-topic', default='/tf_static')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--bt-session', action='store_true', help='serve sequential BT requests on stdin')
    mode.add_argument('--drive-distance', type=float, help='forward metres, instead of turn/reverse')
    mode.add_argument('--odom-entry', action='store_true')
    mode.add_argument('--pre-detour-backup', action='store_true', help='reverse 30 cm before the fire detour')
    mode.add_argument('--fire-route', nargs=2, metavar=('RIGHT_M','GOAL_YAML'),
                      help='one continuous path around the open door to the saved fire pose')
    mode.add_argument('--door-detour', type=float, metavar='LEG_M',
                      help='turn right, drive, turn left, drive, turn left (quarter turns)')
    mode.add_argument('--navigate-json', help='JSON list of map poses')
    mode.add_argument('--detour-json', help='JSON object with route and final door goal')
    parser.add_argument('--drive-speed', type=float, default=0.08)
    parser.add_argument('--drive-timeout', type=float, default=30.0)
    args = parser.parse_args(argv)
    if (not math.isfinite(args.drive_speed) or args.drive_speed <= 0
            or not math.isfinite(args.drive_timeout) or args.drive_timeout < 0
            or (args.drive_distance is not None and (
                not math.isfinite(args.drive_distance) or args.drive_distance <= 0))):
        parser.error('drive distance/speed must be positive; timeout must be nonnegative')
    if args.door_detour is not None and (not math.isfinite(args.door_detour) or args.door_detour <= 0):
        parser.error('door-detour requires a positive distance in metres')
    if args.fire_route:
        leg, path = args.fire_route
        if not math.isfinite(float(leg)) or float(leg) <= 0:
            parser.error('fire-route requires a positive right offset')
        args.fire_route = float(leg), path
    args.poses = args.detour = None
    try:
        if args.navigate_json is not None:
            args.poses = json.loads(args.navigate_json)
            if not isinstance(args.poses, list) or not args.poses:
                raise ValueError('navigate-json requires a nonempty pose list')
            for pose in args.poses:
                check_pose(pose)
        if args.detour_json is not None:
            args.detour = json.loads(args.detour_json)
            check_pose(args.detour['goal'])
            route = args.detour['route']
            if isinstance(route, list) and route:
                for pose in route:
                    check_pose(pose)
            elif (not isinstance(route, dict) or route.get('mode') != 'relative_right'
                  or type(route.get('offset_m')) not in (int, float)
                  or not math.isfinite(route['offset_m']) or route['offset_m'] <= 0):
                raise ValueError('detour route requires poses or relative_right offset_m')
    except (ValueError, TypeError, KeyError) as exc:
        parser.error(str(exc))
    return args


def main(argv=None):
    args = parse_args(argv)

    # All invocations in a domain share the same behavior action names.
    lock = (Path.home() / ('.door_nav2_' + str(int(os.getenv('ROS_DOMAIN_ID', '0'))) + '.lock')).open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('같은 ROS 도메인에서 전용 Nav2가 이미 실행 중입니다.', file=sys.stderr)
        return 1

    import rclpy
    from action_msgs.msg import GoalStatus
    from ament_index_python.packages import get_package_prefix
    from lifecycle_msgs.msg import State, Transition
    from lifecycle_msgs.srv import ChangeState, GetState
    from nav2_msgs.action import BackUp, DriveOnHeading, Spin, FollowPath
    from nav_msgs.msg import Path as RosPath
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from rcl_interfaces.srv import GetParameters
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('door_nav2_client', cli_args=[
        '--ros-args', '-r', f'/tf:={args.tf_topic}', '-r', f'/tf_static:={args.tf_static_topic}'])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    server = controller = None
    follow = path_pub = None
    active_goal = None
    busy = False
    disconnected = select.poll()
    if args.bt_session and not args.check:
        disconnected.register(sys.stdin, select.POLLHUP | select.POLLERR)

    def check_connection():
        if busy and disconnected.poll(0):
            raise KeyboardInterrupt

    clients = []
    services = {}
    logfile = tempfile.NamedTemporaryFile(prefix='limo-nav2-motion-', suffix='.log', delete=False)
    print(f'Nav2 log: {logfile.name}', flush=True)

    last_scan = None
    def scan_update(msg):
        nonlocal last_scan
        if sum(math.isfinite(r) and msg.range_min <= r <= msg.range_max for r in msg.ranges) >= 10:
            last_scan = Time.from_msg(msg.header.stamp).nanoseconds

    def scan_fresh():
        return last_scan is not None and -50000000 <= node.get_clock().now().nanoseconds-last_scan < 500000000

    def wait(future, timeout=None, monitor_scan=False):
        started = time.monotonic()
        while not future.done():
            check_connection()
            if monitor_scan and not scan_fresh():
                raise RuntimeError('우회 중 라이다 갱신 중단')
            if server.poll() is not None:
                raise RuntimeError(f'Nav2 server exited: {server.returncode}')
            if controller is not None and controller.poll() is not None:
                raise RuntimeError(f'Nav2 controller exited: {controller.returncode}')
            if timeout is not None and time.monotonic() - started > timeout:
                raise ServiceResponseTimeout('Nav2 response timed out')
            rclpy.spin_once(node, timeout_sec=0.1)
        return future.result()

    def discover(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if server.poll() is not None:
                raise RuntimeError(f'Nav2 server exited: {server.returncode}')
            rclpy.spin_once(node, timeout_sec=0.05)

    def service(service_type, name, request, attempts=1):
        # Keep response readers alive throughout startup. Fast DDS can discover
        # a request writer before it has matched the corresponding reply reader.
        client = services[name]
        if not client.wait_for_service(timeout_sec=15.0):
            raise RuntimeError(f'Nav2 service unavailable: {name}')
        for attempt in range(attempts):
            future = client.call_async(request)
            try:
                return wait(future, timeout=3.0)
            except ServiceResponseTimeout:
                client.remove_pending_request(future)
                if attempt + 1 == attempts:
                    raise ServiceResponseTimeout(f'Nav2 service response timed out: {name}')
                discover(0.5)

    def transition(value, expected, name='/door_nav2/behavior_server'):
        request = ChangeState.Request()
        request.transition.id = value
        try:
            response = service(ChangeState, name+'/change_state', request)
            if not response.success:
                raise RuntimeError(f'Nav2 lifecycle transition failed: {value}')
        except ServiceResponseTimeout:
            # The transition may already have finished. Never resend it blindly.
            print('Nav2 lifecycle 응답 누락: 실제 서버 상태 확인 중', flush=True)
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            response = service(GetState, name+'/get_state',
                               GetState.Request(), attempts=3)
            if response.current_state.id == expected:
                return
            discover(0.2)
        raise RuntimeError(f'Nav2 lifecycle state did not reach {expected}')

    controller_config=None
    def start_controller(config='fire_controller.yaml'):
        nonlocal controller, follow, path_pub, controller_config
        if controller is not None:
            if controller_config != config:
                raise RuntimeError('우회 컨트롤러 설정 불일치')
            return
        controller_config=config
        # Odometry FollowPath does not require map localization.
        fresh_transform('odom')
        name = '/door_nav2/controller_server'
        for kind, key in ((ChangeState, '/change_state'), (GetState, '/get_state')):
            services[name+key] = node.create_client(kind, name+key)
        path_pub = node.create_publisher(RosPath, '/door_view/fire_path',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        follow = ActionClient(node, FollowPath, '/door_nav2/follow_path')
        clients.append(follow)
        binary = Path(get_package_prefix('nav2_controller')) / 'lib/nav2_controller/controller_server'
        controller = subprocess.Popen([
            str(binary), '--ros-args', '--params-file', str(Path(__file__).with_name(config)),
            '-r', '__ns:=/door_nav2', '-r', f'cmd_vel:={cmd_topic}',
            '-r', f'/tf:={args.tf_topic}', '-r', f'/tf_static:={args.tf_static_topic}',
        ], stdout=logfile, stderr=subprocess.STDOUT, start_new_session=True)
        transition(Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE, name)
        transition(Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE, name)
        if not follow.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('Nav2 FollowPath unavailable')
        print('우회 경로 서버 준비 완료', flush=True)

    paired = False
    entry_active = False

    def execute(client, goal, label):
        nonlocal active_goal, paired
        if args.bt_session:
            fresh_transform('odom')
            check_connection()
        print(label, flush=True)
        # The BT session forwards only this action's accepted velocity stream.
        def active():
            check_connection()
            return active_goal is not None and active_goal.accepted
        isolated = args.bt_session and args.cmd_topic == door_drive.OUTPUT
        with door_drive.bridge(node,active) if isolated else nullcontext():
            sent = client.send_goal_async(goal)
            if paired:
                paired = False
                print('BT_NAV_START', flush=True)
            active_goal = wait(sent)
            if not active_goal.accepted:
                active_goal = None
                raise RuntimeError(f'{label}: goal rejected')
            # A zero time_allowance disables the Nav2 behavior's motion timeout.
            result = wait(active_goal.get_result_async(),monitor_scan=client is follow and entry_active)
            active_goal = None
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'{label}: action status {result.status}')
        print(f'{label}: SUCCEEDED', flush=True)

    def fresh_transform(frame):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            check_connection()
            rclpy.spin_once(node, timeout_sec=0.05)
            try:
                msg = buffer.lookup_transform(frame, 'base_link', Time())
            except TransformException:
                continue
            age = node.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds
            if -50_000_000 <= age < 500_000_000:
                return msg.transform
        if frame == 'map':
            raise RuntimeError(
                '불 탐색 이동 불가: map -> base_link 위치 추정이 없거나 오래됐습니다. '
                '위치 추정을 복구한 뒤 재실행하세요. '
                '~/maps/stops_1213/navdoor/start_map_diag.log 확인. '
                'map 좌표를 임의로 생성하거나 저장 목표를 변경하지 않았습니다.')
        raise RuntimeError(f'{frame} -> base_link unavailable or stale')

    def map_pose(frame='map'):
        transform = fresh_transform(frame)
        p, q = transform.translation, transform.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        return dict(x=p.x, y=p.y, yaw_deg=math.degrees(yaw))

    def turn(angle):
        if abs(angle) <= math.radians(0.5):
            return
        goal = Spin.Goal()
        goal.target_yaw = angle
        execute(spin, goal, f'회전 {math.degrees(angle):+.2f}°')
        discover(0.5)

    def forward(distance, timeout=0, speed=0.08):
        goal = DriveOnHeading.Goal()
        goal.target.x, goal.speed = float(distance), speed
        nanoseconds = round(timeout * 1_000_000_000)
        goal.time_allowance.sec, goal.time_allowance.nanosec = divmod(nanoseconds, 1_000_000_000)
        execute(drive, goal, f'전진 {distance:.3f}m')
        discover(0.5)

    def navigate(pose, speed):
        print(f'map 목표: {pose}', flush=True)
        while True:
            current = map_pose()
            angle, distance = map_delta(current, pose)
            if distance > 0.025:
                turn(angle)
                # Recompute distance after the turn using the actual map pose.
                _, distance = map_delta(map_pose(), pose)
                if distance > 0.025:
                    forward(distance, speed=speed)
                continue
            angle = math.remainder(math.radians(pose['yaw_deg'] - current['yaw_deg']), math.tau)
            if abs(angle) > math.radians(1):
                turn(angle)
                continue
            print('map 목표 도착', flush=True)
            return

    def dispatch(request):
        nonlocal entry_active
        if request.drive_distance is not None:
            forward(request.drive_distance, request.drive_timeout, request.drive_speed)
            print('완료', flush=True)
        elif request.pre_detour_backup:
            # The arm stays in doll pose until this independent action succeeds.
            fresh_transform('odom')
            goal = BackUp.Goal()
            goal.target.x = -0.30
            goal.speed = 0.06
            goal.time_allowance.sec = 12
            execute(backup, goal, '우회 전 후진 30cm')
        elif request.odom_entry:
            from odom_entry import route
            from fire_path import message
            from sensor_msgs.msg import LaserScan
            from rclpy.qos import qos_profile_sensor_data
            scan_sub=node.create_subscription(LaserScan,'/scan',scan_update,qos_profile_sensor_data)
            start_controller('odom_controller.yaml')
            deadline=time.monotonic()+2.
            while not scan_fresh() and time.monotonic()<deadline:
                check_connection()
                discover(.05)
            if not scan_fresh():
                raise RuntimeError('우회 전 라이다 수신 확인 실패')
            entry_active=True
            origin=map_pose('odom')
            poses=route(origin['x'],origin['y'],math.radians(origin['yaw_deg']))
            goal=FollowPath.Goal()
            goal.controller_id='FollowPath'
            goal.goal_checker_id='general_goal_checker'
            goal.path=message(poses,frame='odom')
            path_pub.publish(goal.path)
            print(f'odom 우회 시작 {origin}, 목표 {poses[-1]} (m, m, rad)',flush=True)
            try:
                execute(follow,goal,'오도메트리 우회')
            finally:
                entry_active=False
                node.destroy_subscription(scan_sub)
        elif request.fire_route:
            from fire_path import load_target, route as fire_route, message
            leg, path = request.fire_route
            target = load_target(path)
            # Check localization before creating a controller or sending any
            # paired arm/base motion. Refresh again after lifecycle startup.
            map_pose()
            start_controller()
            current = map_pose()
            goal = FollowPath.Goal()
            goal.controller_id = 'FollowPath'
            goal.goal_checker_id = 'general_goal_checker'
            goal.path = message(fire_route(current, leg, target))
            path_pub.publish(goal.path)
            print(f"map {current} → {target['entry']} → {target['via']} → "
                  f"({target['x']}, {target['y']}, {target['yaw_deg']}°)", flush=True)
            execute(follow, goal, '불 탐색 연속 경로')
        elif request.door_detour is not None:
            door_detour(turn, forward, request.door_detour, request.drive_speed, request.drive_timeout)
            print('고정 우회 완료', flush=True)
        elif request.poses is not None or request.detour is not None:
            poses = request.poses
            if request.detour is not None:
                route = request.detour['route']
                poses = route if isinstance(route, list) else right_corners(
                    map_pose(), request.detour['goal'], route['offset_m'])
                print('오른쪽 우회 경유점:', poses, flush=True)
            for pose in poses:
                navigate(pose, request.drive_speed)
            print('완료', flush=True)
        else:
            goal = Spin.Goal()
            goal.target_yaw = -math.pi / 2
            goal.time_allowance.sec = 0
            execute(spin, goal, '우회전 90°')
            time.sleep(0.5)
            goal = BackUp.Goal()
            goal.target.x = -0.60
            goal.speed = 0.06
            goal.time_allowance.sec = 0
            execute(backup, goal, '후진 60cm')
            print('완료', flush=True)

    exit_code = 0
    try:
        # Create all endpoints before starting the server, including action reply
        # readers, so discovery is not restarted between lifecycle transitions.
        for service_type, name in (
            (ChangeState, '/door_nav2/behavior_server/change_state'),
            (GetState, '/door_nav2/behavior_server/get_state'),
            (GetParameters, '/door_nav2/behavior_server/get_parameters'),
        ):
            services[name] = node.create_client(service_type, name)
        spin = ActionClient(node, Spin, '/door_nav2/spin')
        backup = ActionClient(node, BackUp, '/door_nav2/backup')
        drive = ActionClient(node, DriveOnHeading, '/door_nav2/drive_on_heading')
        clients.extend([spin, backup, drive])
        executable = Path(get_package_prefix('nav2_behaviors')) / 'lib/nav2_behaviors/behavior_server'
        params = Path(__file__).with_name('nav2_motion_humble.yaml')
        # --check cannot publish to the physical base, even during server shutdown.
        cmd_topic = '/door_nav2/check_cmd_vel' if args.check else args.cmd_topic
        server = subprocess.Popen([
            str(executable), '--ros-args', '--params-file', str(params),
            '-r', '__ns:=/door_nav2', '-r', f'cmd_vel:={cmd_topic}',
            '-r', f'/tf:={args.tf_topic}', '-r', f'/tf_static:={args.tf_static_topic}',
        ], stdout=logfile, stderr=subprocess.STDOUT, start_new_session=True)
        change_state = services['/door_nav2/behavior_server/change_state']
        if not change_state.wait_for_service(timeout_sec=15.0):
            raise RuntimeError('Nav2 lifecycle service unavailable')
        discover(1.0)
        transition(Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE)

        request = GetParameters.Request()
        request.names = ['simulate_ahead_time']
        values = service(GetParameters, '/door_nav2/behavior_server/get_parameters',
                         request, attempts=3)
        if values.values[0].double_value != 0.0:
            raise RuntimeError('Nav2 simulate_ahead_time was not loaded as 0.0')
        transition(Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE)

        for client in clients:
            if not client.wait_for_server(timeout_sec=10.0):
                raise RuntimeError('Nav2 behavior action unavailable')
        # A client-side TF lookup alone can succeed before the separate
        # behavior server has discovered its own TF publishers.
        deadline = time.monotonic() + 10
        while not any(ep.node_namespace == '/door_nav2' and (ep.node_name == 'behavior_server' or ep.node_name.startswith('transform_listener_impl_'))
                      for ep in node.get_subscriptions_info_by_topic(args.tf_topic)):
            if time.monotonic() >= deadline:
                raise RuntimeError('Nav2 TF subscription unavailable')
            discover(0.1)
        discover(2.0)
        if args.check:
            if args.require_map:
                print('현재 map 자세:', map_pose(), flush=True)
            print('CHECK OK: Nav2 active, collision prediction=0, no goals sent.', flush=True)
        elif args.bt_session:
            fresh_transform('odom')
            if args.warm_odom:
                start_controller('odom_controller.yaml')
            print(f'Nav2 BT 서버 PID {server.pid}', flush=True)
            print('BT_NAV_READY', flush=True)
            while True:
                # Keep consuming TF while the arm is working.
                if not select.select([sys.stdin], [], [], 0)[0]:
                    discover(0.05)
                    continue
                line = sys.stdin.readline()
                if not line:
                    break
                cmd = json.loads(line)
                paired = isinstance(cmd, dict) and set(cmd) == {'with_pose'}
                if paired:
                    cmd = cmd['with_pose']
                if cmd == ['turn_reverse']:
                    request = parse_args([])
                elif isinstance(cmd, list) and cmd and cmd[0] in (
                        '--drive-distance', '--detour-json', '--navigate-json', '--door-detour', '--fire-route',
                        '--odom-entry', '--pre-detour-backup'):
                    request = parse_args(cmd)
                else:
                    raise ValueError('Unknown BT motion request')
                busy = True
                dispatch(request)
                if paired:
                    raise RuntimeError('No base motion for paired arm pose')
                busy = False
                print('BT_NAV_DONE', flush=True)
        else:
            dispatch(args)
    except KeyboardInterrupt:
        print('사용자 중단', flush=True)
        exit_code = 130
    except Exception as exc:
        print(str(exc), file=sys.stderr, flush=True)
        exit_code = 1
    finally:
        busy = False
        if active_goal is not None and active_goal.accepted and server.poll() is None:
            try:
                wait(active_goal.cancel_goal_async(), timeout=3.0)
                wait(active_goal.get_result_async(), timeout=3.0)
            except Exception as exc:
                print(f'Nav2 cancel: {exc}', file=sys.stderr)
        for process in (controller, server):
            if process is not None and process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        lock.close()
        logfile.close()
        for client in clients:
            client.destroy()
        for client in services.values():
            node.destroy_client(client)
        node.destroy_node()
        rclpy.shutdown()
        if exit_code == 1:
            print(Path(logfile.name).read_text()[-4000:], file=sys.stderr)
    return exit_code


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGHUP, signal.default_int_handler)
    sys.exit(main())
