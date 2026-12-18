"""Replay only the 12:16 door grasp. Default checks current arm position without moving."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import signal
import subprocess
import sys

import arm_pose

TRACE_SHA = '40f2841331ec3268b36062991115756daa7354ad84d81da8dd96a955ef259bab'


def read_trace():
    raw = (Path(__file__).parent/'replay/door_121632.json').read_bytes()
    if hashlib.sha256(raw).hexdigest() != TRACE_SHA:
        raise ValueError('Recorded trajectory changed')
    return json.loads(raw)


def timed_points(start, previous, targets):
    """Rebuild the original 30 Hz / 24 deg/s timing, including chunk boundaries."""
    ns = 0
    points = []
    for target in targets:
        arm_pose.bounded(target)
        travel = max(arm_pose.distance(start, target), arm_pose.distance(previous, target))
        ns += math.ceil(max(1/30, travel/24)*1e9)
        points.append((ns, target))
        start = previous = target
    return points


def playback(trace, sample, send, check_only):
    previous = None
    for i, segment in enumerate(trace['segments']):
        measured = sample()
        delta = arm_pose.distance(measured, segment['start'])
        print(f'구간 {i+1} 진입 오차 {delta:.1f}° (오차 제한 없음)', flush=True)
        if check_only:
            print('시작자세 오차 표시 완료. 팔 명령 없음.')
            return
        points = timed_points(measured, previous or measured, segment['targets'])
        print(f'문잡기 {i+1}/8  목표 {len(points)}개  {points[-1][0]/1e9:.2f}초', flush=True)
        closing = i == len(trace['segments']) - 1
        send(points, closing=closing)
        previous = points[-1][1]
        actual = sample()
        arm_pose.report_pose_error(f'replay {i+1}', actual, previous)
    print(f'관절 재생 완료. 그리퍼 실측 {actual[-1]:.2f}°. 실제 파지는 직접 확인하세요.')


def container_code():
    # Load the shared arm controller in Jazzy without installing files in the container.
    return """import sys, types
m = types.ModuleType('arm_pose')
sys.modules['arm_pose'] = m
exec(sys.argv[1], m.__dict__)
exec(sys.argv[2], {'__name__': 'replay_client'})
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--check', action='store_true')
    modes.add_argument('--live', action='store_true')
    args = parser.parse_args()
    trace = read_trace()
    for seg in trace['segments']:
        timed_points(seg['start'], seg['start'], seg['targets'])
    cmd = ['docker', 'exec', '-i', 'open_manipulator', 'bash', '-ic',
           'exec python3 -u -c "$1" "$2" "$3" "$4" "$5"', 'replay-door',
           container_code(), Path(arm_pose.__file__).read_text(), Path(__file__).read_text(),
           json.dumps(trace), 'live' if args.live else 'check']
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, start_new_session=True)
    try:
        return proc.wait()
    finally:
        proc.stdin.close()
        if proc.poll() is None:
            proc.wait(timeout=12)


if __name__ == 'replay_client':
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        arm_pose.run('replay', json.loads(sys.argv[3]), sys.argv[4] != 'live', playback=playback)
    except (RuntimeError, ValueError) as exc:
        sys.exit(str(exc))
elif __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
