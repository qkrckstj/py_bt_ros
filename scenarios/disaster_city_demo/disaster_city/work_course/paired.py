"""Small, ordered command channel over SSH. No ROS discovery across machines."""
import json
import math
import os
import subprocess
import time

TIMEOUT = 2.


def remote(mode):
    host = os.environ['COURSE_LIMO_HOST']
    if not host or host.startswith('-'):
        raise ValueError('COURSE_LIMO_HOST에 wego@리모IP를 지정하세요.')
    return ['ssh', '-T', '-oBatchMode=yes', '-oStrictHostKeyChecking=yes',
            '-oConnectTimeout=5', host,
            'cd ~/work_course_pair/scenarios/disaster_city_demo && '
            'bash scripts/paired_robot.sh ' + mode]


def valid_pose(pose):
    return (isinstance(pose, (tuple, list)) and len(pose) == 3
            and all(type(x) in (int, float) and math.isfinite(x) for x in pose))


def prepare():
    from .profile import build
    result = subprocess.run(remote('capture'), stdout=subprocess.PIPE, text=True,
                            check=True, timeout=60)
    pose = json.loads(result.stdout)
    if not valid_pose(pose):
        raise ValueError('리모의 출발 자세가 유효하지 않습니다.')
    cfg = build(phase2=True, prepared_pose=pose, merge=True,
                third=os.getenv("COURSE_THIRD") == "1")
    print('실물 출발 자세 x=%.3f, y=%.3f, yaw=%.1f°' %
          (pose[0], pose[1], math.degrees(pose[2])), flush=True)
    for i, (x, y) in enumerate(cfg['starts'][1:], 2):
        print(f'가상 리모 {i} 출발 위치 x={x:.3f}, y={y:.3f}', flush=True)


class Channel:
    """Nonblocking newline-framed JSON on two pipes, with bounded input."""
    def __init__(self, reader, writer):
        self.reader, self.writer = reader, writer
        os.set_blocking(reader, False)
        os.set_blocking(writer, False)
        self.buffer = b''

    def send(self, **packet):
        data = (json.dumps(packet, allow_nan=False) + '\n').encode()
        if len(data) > 4096 or os.write(self.writer, data) != len(data):
            raise ConnectionError('명령 전송 실패')

    def receive(self):
        if b'\n' not in self.buffer:
            try:
                data = os.read(self.reader, 4096)
            except BlockingIOError:
                return None
            if not data:
                raise ConnectionError('SSH 연결 종료')
            self.buffer += data
        if len(self.buffer) > 4096:
            raise ValueError('명령 크기 초과')
        if b'\n' not in self.buffer:
            return None
        line, self.buffer = self.buffer.split(b'\n', 1)
        return json.loads(line)


class Pair:
    """One in-flight exchange. A goal is never replayed on reconnect."""
    def __init__(self, pose, target):
        self.process = subprocess.Popen(remote('serve'), stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, bufsize=0)
        self.channel = Channel(self.process.stdout.fileno(), self.process.stdin.fileno())
        self.pending = dict(prepare=pose, target=target)
        self.problem = '실물 연결 대기'
        self.fault = ''
        self.state = 'connecting'
        self.version = None
        self.seq = 0
        self.waiting = False
        self.deadline = time.monotonic() + 15.
        self.goal_deadline = math.inf
        self.stopping = False

    def dispatch(self, version, pose, *, doorway=False):
        if self.fault or self.problem or self.state not in ('ready', 'arrived'):
            raise RuntimeError(self.fault or self.problem or '실물 도착 대기')
        self.version = version
        self.pending = dict(goal=pose, version=version, doorway=doorway)
        self.state = 'sending'
        self.goal_deadline = time.monotonic() + 180.

    def arrived(self, robot):
        return (not self.fault and self.version == robot['version']
                and self.state == 'arrived')

    def stop(self, reason):
        if not self.stopping:
            self.fault = reason
            self.stopping = True
            self.pending = dict(stop=True)

    def pump(self, now):
        if self.state in ('closed', 'stopped'):
            return
        try:
            if now >= self.deadline:
                raise TimeoutError('실물 응답 시간 초과')
            if now >= self.goal_deadline:
                self.stop('공동 목표 도착 시간 초과')
            if self.waiting:
                reply = self.channel.receive()
                if reply is None:
                    return
                if reply['seq'] != self.seq:
                    raise ValueError('실물 응답 순서 오류')
                if self.seq == 1 and reply.get('gate') is not True:
                    raise ValueError('실물 합류 코스 버전을 확인하세요. 터미널 1부터 다시 실행하세요.')
                self.waiting = False
                self.problem = reply['problem']
                state = reply['state']
                if state in ('failed', 'stopped'):
                    self.state = state
                    self.stop(self.problem or '실물 정지')
                    if state == 'stopped':
                        return
                elif not self.pending:
                    if reply['version'] != self.version:
                        raise ValueError('실물 목표 번호 불일치')
                    self.state = state
                    if state == 'arrived':
                        self.goal_deadline = math.inf
            self.seq += 1
            self.channel.send(seq=self.seq, **self.pending)
            self.pending = {}
            self.waiting = True
            if self.seq > 1:
                self.deadline = now + TIMEOUT
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.stop(str(exc))
            self.state = 'closed'
            self.process.stdin.close()

    def close(self):
        self.process.stdin.close()  # EOF also requests cancellation on the robot.
        try:
            self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            self.process.wait(timeout=3)
        self.process.stdout.close()


if __name__ == '__main__':
    try:
        prepare()
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        raise SystemExit(f'paired 출발 자세 수신 실패. 리모 실행 터미널을 확인하세요. {exc}') from None
