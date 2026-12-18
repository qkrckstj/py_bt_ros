"""Own two long-lived Nav2 stacks, independent of a single BT client."""
import fcntl
import os
from pathlib import Path
import selectors
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
CACHE = Path.home()/'.cache/door_bt'
DOMAIN = str(int(os.environ.get('ROS_DOMAIN_ID', '0')))
COMMANDS = {
    'door': ([sys.executable, '-su', str(HERE/'nav_link.py'), '--server'], 'BT_NAV_READY'),
    'map': ([sys.executable, '-su', str(HERE.parent/'go_saved_pose/nav_warm.py')], 'SAVED_NAV_READY')
}


def main():
    CACHE.mkdir(mode=0o700, parents=True, exist_ok=True)
    lock = (CACHE/f'nav-{DOMAIN}.pair.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        sys.exit('이 ROS 도메인의 Nav2 두 서버가 이미 관리 중입니다.')
    alive = True
    def shutdown(*_):
        nonlocal alive
        alive = False
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, shutdown)
    procs, buffers, ready = {}, {}, set()
    next_start = dict.fromkeys(COMMANDS, 0)
    selector = selectors.DefaultSelector()
    try:
        while alive:
            for name, (cmd, _) in COMMANDS.items():
                if name in procs or time.monotonic() < next_start[name]:
                    continue
                p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                     bufsize=0, start_new_session=True)
                procs[name] = p
                buffers[name] = b''
                selector.register(p.stdout, selectors.EVENT_READ, name)
                print(f'[{name}] 시작 PID {p.pid}', flush=True)
            for key, _ in selector.select(.3):
                name = key.data
                chunk = os.read(key.fileobj.fileno(), 65536)
                if not chunk:
                    p = procs[name]
                    selector.unregister(key.fileobj)
                    p.stdout.close()
                    if p.poll() is None:
                        p.wait(timeout=5)
                    del procs[name]
                    ready.discard(name)
                    next_start[name] = time.monotonic() + 3
                    print(f'[{name}] 연결 종료. 3초 뒤 서버 재시작 (주행 명령 재생 없음)', flush=True)
                    continue
                buffers[name] += chunk
                while b'\n' in buffers[name]:
                    raw, buffers[name] = buffers[name].split(b'\n', 1)
                    line = raw.decode(errors='replace')
                    print(f'[{name}] {line}', flush=True)
                    if line == COMMANDS[name][1] and name not in ready:
                        ready.add(name)
                        if len(ready) == len(COMMANDS):
                            print('NAV_PAIR_READY | 문·일반 Nav2 준비 완료', flush=True)
    finally:
        selector.close()
        for p in procs.values():
            if p.poll() is None:
                p.terminate()
        for p in procs.values():
            try:
                p.wait(timeout=30)
            except subprocess.TimeoutExpired:
                print(f'종료 응답 지연 PID {p.pid}', file=sys.stderr)
                p.kill()
                p.wait()
            finally:
                p.stdout.close()
        lock.close()
        print('Nav2 관리자 종료', flush=True)


if __name__ == '__main__':
    main()
