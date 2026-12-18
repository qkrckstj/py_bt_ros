"""Readiness and command ownership for the local work-pose Nav2 session."""
import os
import signal
import subprocess
import time
from contextlib import contextmanager

OUTPUT = '/saved_pose_nav/velocity'


def shutdown_group(proc):
    # Only signal the launch group we created, including a stalled planner.
    if proc is None:
        return
    for sig, seconds in ((signal.SIGINT, 12), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
        try:
            if sig == signal.SIGINT and proc.poll() is None:
                proc.send_signal(sig)
            else:
                os.killpg(proc.pid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            proc.poll()
            try:
                os.killpg(proc.pid, 0)
            except ProcessLookupError:
                proc.wait(timeout=2)
                return
            time.sleep(.1)
    proc.wait(timeout=2)


def prepare(start, verify, stop, retries=2):
    """Never retry a navigation action. Only restart our stack before a goal."""
    for attempt in range(retries+1):
        start()
        try:
            verify()
            return
        except RuntimeError as exc:
            stop()
            if attempt == retries:
                raise
            print(f'Nav2 준비 실패 ({exc}). 출발 전 재시작 {attempt+1}/{retries}', flush=True)


def check_stack(node, client, proc, isolated, timeout=30., *, standby=False):
    import rclpy
    from lifecycle_msgs.srv import GetState
    from lifecycle_msgs.msg import State
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import QoSProfile, DurabilityPolicy

    needed = {'map_server','bt_navigator','planner_server','controller_server','velocity_smoother'}
    services = {k:node.create_client(GetState, '/'+k+'/get_state') for k in needed}
    maps = {}
    def receive(topic, msg):
        if (msg.header.frame_id == 'map' and msg.info.width and msg.info.height
                and len(msg.data) == msg.info.width * msg.info.height):
            maps[topic] = (msg.info.width,msg.info.height,round(msg.info.resolution,6),
                           round(msg.info.origin.position.x,4),round(msg.info.origin.position.y,4))
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscriptions=[node.create_subscription(OccupancyGrid, topic,
                   lambda msg,key=topic: receive(key,msg),qos)
                   for topic in ('/map','/global_costmap/costmap')]
    deadline=time.monotonic()+timeout
    map_deadline=time.monotonic()+min(14.,timeout)
    pending={}
    next_poll={}
    try:
        while True:
            rclpy.spin_once(node,timeout_sec=.05)
            now=time.monotonic()
            if proc is not None and proc.poll() is not None:
                raise RuntimeError('Nav2 실행 프로세스 종료')
            for k in tuple(needed):
                if k in pending:
                    f,t=pending[k]
                    if f.done():
                        del pending[k]
                        if f.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                            needed.remove(k)
                    elif now-t>1.5:
                        services[k].remove_pending_request(f)
                        del pending[k]
                if (k in needed and k not in pending and now>=next_poll.get(k,0)
                        and services[k].service_is_ready()):
                    pending[k]=(services[k].call_async(GetState.Request()),now)
                    next_poll[k]=now+.3
            if now>map_deadline and ('map_server' in needed or '/map' not in maps):
                raise RuntimeError('지도 서버 활성화 또는 /map 수신 시간 초과')
            matched=len(maps)==2 and len(set(maps.values()))==1
            output_ok=not isolated or (node.count_publishers(OUTPUT)==1 and
                                        (standby or node.count_publishers('/cmd_vel')==0))
            if not needed and matched and output_ok and client.server_is_ready():
                print('지도 서버 활성화, 지도·전역 비용지도 크기 및 Nav2 준비 확인',flush=True)
                return
            if now>deadline:
                raise RuntimeError(f'Nav2 준비 시간 초과 {sorted(needed)} 지도={maps} 속도 출력={output_ok}')
    finally:
        for sub in subscriptions:
            node.destroy_subscription(sub)
        for service in services.values():
            node.destroy_client(service)


@contextmanager
def velocity_bridge(node, guard=None):
    """Only the lifetime of an accepted approach goal permits Nav2 drive output."""
    from geometry_msgs.msg import Twist
    if node.count_publishers('/cmd_vel') or node.count_publishers(OUTPUT)!=1:
        raise RuntimeError('Nav2 속도 출력 소유권 확인 실패')
    pub=node.create_publisher(Twist,'/cmd_vel',1)
    sub=None
    def forward(msg):
        if node.count_publishers('/cmd_vel')!=1 or node.count_publishers(OUTPUT)!=1:
            raise RuntimeError('주행 중 속도 발행기 변경')
        if guard is not None:
            guard(msg)
        pub.publish(msg)
    try:
        sub=node.create_subscription(Twist,OUTPUT,forward,1)
        yield
    finally:
        if sub is not None:
            node.destroy_subscription(sub)
        try:
            for _ in range(3):
                pub.publish(Twist())
                time.sleep(.03)
        finally:
            node.destroy_publisher(pub)


def location(suffix):
    from pathlib import Path
    folder = Path.home()/'.cache/door_bt'
    folder.mkdir(mode=0o700, parents=True, exist_ok=True)
    return folder / ('nav-' + str(int(os.getenv('ROS_DOMAIN_ID','0'))) + suffix)


def stack_lock():
    import fcntl
    lock = location('.stack.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise RuntimeError('일반 Nav2 실행 중')
    return lock


def managed():
    import fcntl
    with location('.pair.lock').open('a') as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
    return False


def ready_file():
    return location('.map.ready')


def mark_ready(pid):
    tmp = location('.map.tmp')
    tmp.write_text(str(pid))
    tmp.replace(ready_file())


def warm_pid():
    from pathlib import Path
    try:
        pid = int(ready_file().read_text())
        if pid > 0 and b'nav_goal.launch.py' in Path(f'/proc/{pid}/cmdline').read_bytes():
            return pid
    except (OSError, ValueError):
        pass
    return None
