"""Replace the localizer using its last accepted pose as a matching seed.

Run on LIMO after sourcing Humble and wego_ws. Sends no movement goals.
"""
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time


def processes():
    result = {}
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            argv = [a.decode(errors='replace') for a in
                    (entry / 'cmdline').read_bytes().split(b'\0') if a]
        except OSError:
            continue
        result[int(entry.name)] = argv
    return result


def main():
    folder = Path.home() / 'maps/stops_1213/navdoor'
    script = folder / 'start_map_tf.py'
    staged = script.with_name(script.name + '.new')
    if not staged.is_file():
        raise RuntimeError(f'수정본 없음: {staged}')
    running = processes()
    for pid, argv in running.items():
        if '--live' in argv and any(Path(a).name in ('demo.py', 'go.py') for a in argv):
            raise RuntimeError(f'주행 실행본 PID {pid}가 남아 있어 위치 추정 교체를 중단합니다.')
    old = [pid for pid, argv in running.items()
           if any(Path(a) == script for a in argv)]
    if len(old) > 1:
        raise RuntimeError(f'위치 추정기가 중복 실행 중입니다: {old}')

    accepted = None
    with (folder / 'start_map.log').open() as log:
        for line in log:
            try:
                row = list(map(float, line.split()))
            except ValueError:
                continue
            if len(row) == 5 and all(math.isfinite(x) for x in row):
                accepted = row
    if accepted is None:
        raise RuntimeError('마지막 수용 위치 기록이 없어 자동 복구 중심을 정할 수 없습니다.')

    backup = folder / ('before_map_restore.' + str(time.time_ns()))
    backup.mkdir()
    checkpoint = backup / 'resume_pose.json'
    checkpoint.write_text(json.dumps({
        'map_pose': accepted[1:4], 'accepted_at': accepted[0],
        'support': accepted[4], 'usage': 'scan matching seed only',
    }, indent=2) + '\n')
    shutil.copy2(script, backup / script.name)
    for pid in old:
        os.kill(pid, signal.SIGINT)
    deadline = time.monotonic() + 5
    while any(pid in processes() for pid in old) and time.monotonic() < deadline:
        time.sleep(0.1)
    if any(pid in processes() for pid in old):
        raise RuntimeError('기존 위치 추정기가 종료되지 않아 교체를 중단합니다.')
    for name in ('start_map.log', 'start_map_diag.log'):
        if (folder / name).is_file():
            shutil.copy2(folder / name, backup / name)
    os.chmod(staged, script.stat().st_mode & 0o777)
    os.replace(staged, script)
    with (folder / 'start_map.log').open('w') as out, \
            (folder / 'start_map_diag.log').open('w') as err:
        child = subprocess.Popen([
            '/usr/bin/python3', '-s', '-u', str(script),
            '--resume-pose', str(checkpoint),
        ], cwd=folder, stdin=subprocess.DEVNULL, stdout=out, stderr=err,
            start_new_session=True)
    (folder / 'tf.pid').write_text(str(child.pid) + '\n')
    print(f'위치 추정 교체 PID {old} → {child.pid}', flush=True)
    print(f'이전 위치를 탐색 중심으로 사용: {accepted[1:4]}', flush=True)
    print(f'백업: {backup}', flush=True)
    print('차체·팔 명령 및 Nav2 목표는 전송하지 않았습니다.', flush=True)


if __name__ == '__main__':
    main()
