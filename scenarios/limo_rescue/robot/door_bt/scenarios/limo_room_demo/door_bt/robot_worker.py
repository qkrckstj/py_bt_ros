"""One local or SSH operation on LIMO/Humble. Imported offline without ROS dependencies."""
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import threading


def command_args(spec):
    return [os.path.expanduser(arg) for arg in spec['argv']]


def run_command(spec):
    cwd = os.path.expanduser(spec['cwd']) if spec.get('cwd') else None
    marker = spec.get('success_marker')
    process = subprocess.Popen(command_args(spec), cwd=cwd, start_new_session=True,
                               stdout=subprocess.PIPE if marker else None,
                               stderr=subprocess.STDOUT if marker else None, text=True)
    try:
        found = False
        if marker:
            for line in process.stdout:
                print(line, end='', flush=True)
                found = found or marker in line
        if process.wait() != 0:
            raise RuntimeError(f'명령 실패: {spec["argv"]}')
        if marker and not found:
            raise RuntimeError(f'정상 완료 출력 없음: {marker}')
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        if process.stdout is not None:
            process.stdout.close()


def check_commands(cfg):
    for path in (NAV2_SCRIPT, NAV2_SCRIPT.with_name('nav2_motion_humble.yaml')):
        if not path.is_file():
            raise RuntimeError(f'전용 Nav2 파일 없음: {path}')
    for name in ('door_start', 'door_grasp', 'doll_start', 'fire_start'):
        spec = cfg[name]
        argv = command_args(spec)
        if not argv or shutil.which(argv[0]) is None:
            raise RuntimeError(f'{name}: 실행 파일 없음')
        cwd = Path(spec['cwd']).expanduser() if spec.get('cwd') else Path.cwd()
        if not cwd.is_dir():
            raise RuntimeError(f'{name}: 작업 디렉터리 없음: {cwd}')
        for arg in argv[1:]:
            if arg.endswith(('.py', '.sh')) and not (cwd / arg).is_file():
                raise RuntimeError(f'{name}: 파일 없음: {arg}')


def check_arm():
    # A running container alone does not mean its arm controller is running.
    result = subprocess.run([
        'docker', 'exec', 'open_manipulator', 'bash', '-ic',
        'timeout 8 ros2 topic info /leader/joint_trajectory -v',
    ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=15)
    if result.returncode or 'Node name: arm_controller' not in result.stdout:
        raise RuntimeError('OMX 팔 컨트롤러가 준비되지 않았습니다. '
                           'open_manipulator에서 OMX를 먼저 실행하세요. '
                           '/leader/joint_trajectory의 arm_controller 연결이 없습니다.')


NAV2_SCRIPT = Path.home() / 'nav2_turn_reverse/nav2_motion.py'


def nav2_command(kind, values=None):
    argv = [sys.executable, '-s', str(NAV2_SCRIPT)]
    if kind == 'turn_reverse':
        return argv
    if kind == 'check':
        return [*argv, '--check']
    if kind == 'drive':
        return [*argv, '--drive-distance', str(values['distance_m']),
                '--drive-speed', str(values['speed_m_s']),
                '--drive-timeout', str(values['time_allowance_s'])]
    if kind == 'pre_detour_backup':
        return [*argv, '--pre-detour-backup']
    if kind == 'door_detour':
        return [*argv, '--odom-entry']
    if kind == 'navigate':
        return [*argv, '--navigate-json', json.dumps([values])]
    if kind == 'detour':
        return [*argv, '--detour-json', json.dumps(values)]
    raise ValueError(kind)


def check_odometry():
    """Relative motion needs fresh odometry, independent of the map origin."""
    import time
    import rclpy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    rclpy.init(args=[])
    node = rclpy.create_node('door_bt_odom_check')
    try:
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if buffer.can_transform('odom', 'base_link', Time()):
                stamp = buffer.lookup_transform('odom', 'base_link', Time()).header.stamp
                if abs(node.get_clock().now().nanoseconds - Time.from_msg(stamp).nanoseconds) < 500_000_000:
                    print('odom → base_link 수신 확인. 시작 map 좌표 검사 생략.', flush=True)
                    return
        raise RuntimeError('odom → base_link 수신 실패. door_boot.sh와 차체 드라이버를 확인하세요.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def check_inputs():
    try:
        with socket.create_connection(('127.0.0.1', 7090), timeout=2):
            pass
    except OSError as exc:
        raise RuntimeError('Cyclo 7090 연결 실패. Cyclo 백엔드를 시작하고 다시 확인하세요.') from exc
    for topic in ('/camera1/image_raw/compressed', '/joint_states'):
        result = subprocess.run([
            'docker', 'exec', 'cyclo_intelligence', 'bash', '-ic',
            'timeout 8 ros2 topic echo --once --qos-reliability best_effort --field header "$1"',
            'door-input', topic,
        ], capture_output=True, text=True, timeout=15)
        if result.returncode or 'stamp:' not in result.stdout:
            raise RuntimeError(f'OMX 입력 수신 실패 {topic} {result.stderr.strip()}')


def execute(op, arg):
    if op == 'check_inputs':
        return check_inputs()
    if op == 'stop_legacy_nav2':
        return run_command({'argv': [sys.executable, '-s', '-u', '-c', arg,
                                     '--stop-legacy-only']})
    if op == 'command':
        return run_command(arg)
    if op == 'joint1_torque':
        if arg['mode'] not in ('check', 'off', 'on'):
            raise ValueError('invalid joint1 torque mode')
        return run_command({'argv': [
            'docker', 'exec', '-i', 'open_manipulator', 'bash', '-ic',
            'exec python3 -u -c "$1" "$2"', 'door-bt-joint1',
            arg['source'], arg['mode'],
        ]})
    if op in ('check', 'preflight'):
        check_commands(arg)
        check_arm()
        check_odometry()
        if op == 'preflight':
            return
    if op not in ('check', 'drive', 'turn_reverse', 'navigate', 'detour', 'door_detour'):
        raise ValueError(op)
    return run_command({'argv': nav2_command(op, arg)})



def interrupt(*_):
    raise KeyboardInterrupt


def watch_connection():
    if not os.read(0, 1):
        os.kill(os.getpid(), signal.SIGINT)


if __name__ == '__main__':
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupt)
    threading.Thread(target=watch_connection, daemon=True).start()
    try:
        execute(*json.loads(sys.argv[1]))
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as exc:
        print(f'리모 작업 실패: {exc}', file=sys.stderr)
        sys.exit(1)
