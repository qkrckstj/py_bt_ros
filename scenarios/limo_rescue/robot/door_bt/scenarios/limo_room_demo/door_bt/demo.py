"""Run the door BT on the laptop or directly on LIMO (--local). Default: simulated IO with no connection."""
import argparse
import asyncio
import contextlib
import os
from pathlib import Path
import sys
from subprocess import SubprocessError

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT', '1')

from scenarios.limo_room_demo.door_bt.mission import Mission, validate

DOLL_RESUME = ('doll_home', 'grasp_doll')
STEPS = ('approach_door', 'door_start', 'grasp_door', 'joint1_torque_off',
         'turn_reverse', 'joint1_torque_on', 'doll_start', 'pre_detour_backup', 'fire_start', 'detour_right', 'move_to_candle2', 'search_fire', 'fold_for_travel') + DOLL_RESUME


class SimRobot:
    """Record ordered work; blanks stay blanks, with no invented robot poses."""
    def __init__(self):
        self.events = []

    def record(self, operation, value):
        self.events.append((operation, value))
        print(f'  mock {operation}: {value}', flush=True)

    def pose(self, spec, motion=None):
        if motion:
            print('  동시 실행 후 양쪽 완료 대기', flush=True)
            op, payload = motion
            if op == 'drive':
                self.drive_on_heading(payload)
            elif op == 'door_detour':
                self.detour(payload)
            else:
                raise ValueError(op)
        kind = spec['argv'][-1] if spec['argv'] else 'door'
        self.command(kind + '_start', spec)

    def drive_on_heading(self, spec):
        self.record('drive_on_heading', spec)

    def motion(self, op, values):
        if op != 'pre_detour_backup':
            raise ValueError(op)
        self.record(op, '인형잡기 준비자세 유지, 후진 30cm (0.06 m/s)')

    def turn_reverse(self):
        self.record('turn_reverse', None)

    def command(self, name, spec):
        self.record(name, spec)

    def joint1_torque(self, enabled):
        self.record('joint1_torque_on' if enabled else 'joint1_torque_off', {'motor_id': 11})

    def task(self, name):
        self.record(name, {
            'extinguish': 'run_hybrid.sh --live',
            'move_to_doll': '외벽 추정 → 인형 작업 위치 → 정밀 정렬',
            'doll_home': 'FT79 omx.sh home',
            'grasp_doll': 'FT79 omx.sh fixed',
            'return_to_start': '오도메트리 후진 20cm (최대 0.32m/s) → 좌회전 150° (최대 0.30rad/s) → 지도 확인 → 출발선 복귀',
        }[name])

    def move_to_candle2(self):
        self.record('move_to_candle2', '외벽 추정 → 초 2번 고정 작업 위치 → 정밀 정렬')

    def detour(self, spec):
        self.record('right_detour', spec)
        print('  우회 시작 자세 기준 → 기록된 우측 우회 경로 → 방 입구 (odom FollowPath)')


def run_tree(cfg, io, start_at='approach_door', *, display=False, preview=False):
    from modules.bt_constructor import build_behavior_tree
    agent = Mission(cfg, io)
    tree = build_behavior_tree(agent, str(HERE / 'default_bt.xml'),
                               'scenarios.limo_room_demo.door_bt')
    if start_at not in STEPS:
        raise ValueError(f'알 수 없는 시작 단계: {start_at}')
    if start_at == 'search_fire':
        start_at = 'move_to_candle2'
    if start_at == 'fire_start':
        start_at = 'detour_right'
    index = next(i for i, child in enumerate(tree.children) if child.name == start_at)
    # Preserve the navigation-only contract of --from-step move_to_candle2.
    tree.children = tree.children[index:index+1] if start_at == 'move_to_candle2' else tree.children[index:]
    # Run once: no retick, automatic retry, or replay of a completed model.
    if not display:
        return asyncio.run(tree.run(agent, {})).name == 'SUCCESS'
    from scenarios.limo_room_demo.door_bt.display_state import StatusFeed
    feed = StatusFeed([node.name for node in tree.children], cfg, preview)
    agent.display = feed
    outcome = 'interrupted'
    try:
        ok = asyncio.run(tree.run(agent, {})).name == 'SUCCESS'
        outcome = 'success' if ok else 'failure'
        return ok
    finally:
        feed.finish(outcome)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--preview', action='store_true', help='simulate steps for the laptop viewers, no motion')
    modes.add_argument('--dry-run', action='store_true')
    modes.add_argument('--check', action='store_true', help='validate complete live configuration offline')
    modes.add_argument('--check-live', action='store_true', help='check remote files and Nav2 without moving')
    modes.add_argument('--live', action='store_true', help='connect via SSH and move the real robot')
    parser.add_argument('--local', action='store_true', help='run workers on this LIMO without SSH')
    parser.add_argument('--config', type=Path, default=HERE / 'demo.yaml')
    parser.add_argument('--from-step', choices=STEPS, default='approach_door',
                        help='resume at this step without replaying skipped actions')
    args = parser.parse_args(argv)
    if args.from_step == 'search_fire':
        args.from_step = 'move_to_candle2'
    cfg = yaml.safe_load(args.config.read_text())
    validate(cfg, live=args.live or args.check or args.check_live)
    if args.check:
        print('설정 형식 확인 완료. 리모 파일·ROS·문 우회 경로는 현장 확인 필요.')
        return 0
    from modules.utils import set_config
    set_config(str(args.config))
    if args.live or args.check_live:
        from scenarios.limo_room_demo.door_bt.live import LiveRobot
        backend = LiveRobot(cfg, local=args.local, check_only=args.check_live)
    else:
        print('모의 실행: ROS·SSH·로봇 명령 없음. 실물 준비 완료를 뜻하지 않습니다.', flush=True)
        backend = contextlib.nullcontext(SimRobot())
    with backend as io:
        if args.live and args.from_step != 'move_to_candle2':
            io.check_finish()
            if args.from_step == 'fold_for_travel':
                io.resume_after_fire = True
            elif args.from_step not in DOLL_RESUME:
                io.connect_nav(check_map=args.from_step not in ('detour_right','fire_start','pre_detour_backup'))
        if args.check_live:
            io.check_live(cfg)
            print('리모 실행 파일·OMX·Nav2 연결 확인 완료. 주행·팔 명령 없음.')
            return 0
        print(f'BT 시작 단계: {args.from_step}', flush=True)
        if args.from_step in DOLL_RESUME:
            print('인형 작업 위치에서 시작. 인형 동작 완료 후 팔 접기 → 출발선 자동 복귀',flush=True)
        elif args.from_step == 'fold_for_travel':
            print('불 끄기 이후 재개. 팔 접기 → 인형 앞 이동·정렬 → FT79 home → fixed → 팔 접기 → 출발선 복귀',flush=True)
        elif args.from_step == 'move_to_candle2':
            print('현재 위치에서 초 2번 작업 위치 이동 및 정밀 정렬. OMX 동작 없음.', flush=True)
        else:
            print('문 접근·개방: 기존 충돌 검사 OFF / 방 입구 이후 초 2번 고정 이동 및 정밀 정렬 → 불끄기 → 팔 접기 → 인형 위치 정렬 → FT79 home → fixed → 팔 접기 → 출발선 복귀', flush=True)
        if args.from_step != 'move_to_candle2':
            print('인형 작업 후 자동 후진 20cm → 좌회전 150°. 후방 사각지대와 회전 공간 확인 필요.', flush=True)
        ok = run_tree(cfg, io, start_at=args.from_step,
                      display=args.local and (args.live or args.preview), preview=args.preview)
    print('BT 완료' if ok else 'BT 중단', flush=True)
    return 0 if ok else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (ValueError, KeyError, OSError, RuntimeError, SubprocessError) as exc:
        print(f'실행 중단: {exc}', file=sys.stderr)
        sys.exit(1)
