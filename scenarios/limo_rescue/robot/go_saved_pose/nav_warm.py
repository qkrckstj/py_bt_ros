"""Start the isolated map Nav2 launch once. Never send a goal or create a base publisher."""
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import nav_session


def main():
    import rclpy
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions

    root = Path(__file__).resolve().parent
    lock = nav_session.stack_lock()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('saved_nav_standby')
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    process = None
    log = tempfile.NamedTemporaryFile(prefix='saved-pose-nav2-', suffix='.log', delete=False)
    def stop(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    try:
        until = time.monotonic() + 1.2
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
        names = {n for n, ns in node.get_node_names_and_namespaces() if ns == '/'}
        if names & {'bt_navigator','planner_server','controller_server'} or client.server_is_ready():
            raise RuntimeError('다른 일반 Nav2가 실행 중입니다. 기존 서버를 종료하지 않습니다.')
        own_map = 'map_server' not in names and node.count_publishers('/map') == 0
        process = subprocess.Popen([
            'ros2', 'launch', str(root/'nav_goal.launch.py'),
            'params_file:='+str(root/'search_nav2.yaml'), 'isolate_velocity:=true',
            'start_map_server:='+str(own_map).lower()],
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        print(f'일반 Nav2 PID {process.pid} 로그 {log.name}', flush=True)
        nav_session.check_stack(node, client, process, True, standby=True)
        nav_session.mark_ready(process.pid)
        print('SAVED_NAV_READY', flush=True)
        lost = None
        while process.poll() is None:
            rclpy.spin_once(node, timeout_sec=.3)
            ok = client.server_is_ready() and node.count_publishers(nav_session.OUTPUT) == 1
            if ok:
                lost = None
            elif lost is None:
                lost = time.monotonic()
            elif time.monotonic()-lost > 6:
                raise RuntimeError('일반 Nav2 연결 유실')
        raise RuntimeError('일반 Nav2 프로세스 종료')
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        nav_session.ready_file().unlink(missing_ok=True)
        nav_session.shutdown_group(process)
        log.close()
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()
        lock.close()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError) as exc:
        sys.exit(str(exc))
