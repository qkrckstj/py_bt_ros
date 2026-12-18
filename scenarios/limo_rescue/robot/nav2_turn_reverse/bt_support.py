"""LIMO startup without the default Nav2 navigation stack. No motion goals."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

BASE = Path.home() / 'maps/stops_1213/navdoor'
LOCALIZERS = ('start_map_tf.py', 'tf.py', 'pull_tf.py')
NAV_PACKAGES = (
    'nav2_controller', 'nav2_planner', 'nav2_behaviors', 'nav2_bt_navigator',
    'nav2_velocity_smoother', 'nav2_waypoint_follower', 'nav2_smoother',
)


def command(pid):
    try:
        return [part.decode(errors='replace') for part in
                (Path('/proc') / str(pid) / 'cmdline').read_bytes().split(b'\0') if part]
    except (OSError, ValueError):
        return []


def default_navigation(argv):
    if not argv:
        return False
    # The BT namespace, and unrelated robot namespaces, are never stopped.
    namespaces = [arg.split(':=', 1)[1] for arg in argv
                  if arg.startswith(('__ns:=', 'namespace:='))]
    if any(value.strip('/') for value in namespaces):
        return False
    if 'nav2_bringup' in argv and any(arg in argv for arg in (
            'navigation_launch.py', 'bringup_launch.py')):
        return True
    executable = argv[0]
    if any('/' + package + '/' in executable for package in NAV_PACKAGES):
        return True
    if '/nav2_lifecycle_manager/' in executable:
        return '__node:=lifecycle_manager_navigation' in argv
    if Path(executable).name in ('component_container', 'component_container_isolated'):
        return '__node:=nav2_container' in argv
    return False


def navigation_pids():
    return [int(p.name) for p in Path('/proc').iterdir()
            if p.name.isdigit() and int(p.name) != os.getpid()
            and default_navigation(command(int(p.name)))]


def stop_default_navigation():
    pids = navigation_pids()
    if not pids:
        (BASE / 'nav.pid').unlink(missing_ok=True)
        print('기본 Nav2 주행 스택 없음. BT 전용 구성 유지.', flush=True)
        return
    for sig, seconds in ((signal.SIGINT, 4), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
        for pid in pids:
            if not default_navigation(command(pid)):
                continue
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
            except PermissionError as exc:
                raise RuntimeError(f'기본 Nav2 PID {pid} 종료 권한 없음') from exc
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            pids = [pid for pid in pids if default_navigation(command(pid))]
            if not pids:
                (BASE / 'nav.pid').unlink(missing_ok=True)
                print('기본 Nav2 주행 스택 종료. /door_nav2 전용 서버 사용.', flush=True)
                return
            time.sleep(0.1)
    raise RuntimeError(f'기본 Nav2 프로세스 종료 실패: {pids}')


def existing_localizer():
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        argv = command(int(entry.name))
        for arg in argv[1:]:
            if Path(arg).name not in LOCALIZERS:
                continue
            try:
                directory = (entry / 'cwd').resolve()
                path = Path(arg) if Path(arg).is_absolute() else directory / arg
                if path.resolve().parent == BASE.resolve():
                    return path.name
            except OSError:
                continue
    return None


def start_support(localizer):
    stop_default_navigation()
    # Existing helper starts only the base and lidar drivers; no velocity goals.
    subprocess.run([sys.executable, '-s', str(BASE / 'door_inputs.py')], cwd=BASE, check=True)
    for proc in Path('/proc').iterdir():
        if proc.name.isdigit() and any(Path(a).name=='wall16.py' for a in command(int(proc.name))[1:]):
            raise RuntimeError('별도 외벽 위치 추정 실행 중. 중복 기동하지 않습니다.')
    current = existing_localizer()
    if current:
        print(f'기존 map 위치 추정 유지: {current}', flush=True)
    else:
        script = BASE / localizer
        if not script.is_file():
            raise RuntimeError(f'위치 추정 파일 없음: {script}')
        stem = {'start_map_tf.py': 'start_map', 'tf.py': 'tf', 'pull_tf.py': 'pull_map'}[localizer]
        with (BASE / (stem + '.log')).open('w') as out, \
             (BASE / (stem + '_diag.log')).open('w') as err:
            process = subprocess.Popen([sys.executable, '-s', '-u', str(script)],
                                       cwd=BASE, stdin=subprocess.DEVNULL,
                                       stdout=out, stderr=err, start_new_session=True)
        (BASE / 'tf.pid').write_text(str(process.pid) + '\n')
        print(f'map 위치 추정 기동: {localizer}', flush=True)
    print('기본 Nav2는 기동하지 않습니다. BT 실행 시 /door_nav2만 기동합니다.', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stop-legacy-only', action='store_true')
    parser.add_argument('--localizer', choices=LOCALIZERS, default='start_map_tf.py')
    args = parser.parse_args()
    if args.stop_legacy_only:
        stop_default_navigation()
    else:
        start_support(args.localizer)


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f'BT 전용 구성 준비 실패: {exc}', file=sys.stderr)
        sys.exit(1)
