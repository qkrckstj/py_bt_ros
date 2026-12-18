"""SSH or local LIMO transport. No connection is opened during import or configuration checks."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_EXCEPTION
import json
import shlex
import subprocess
import tempfile

from .robot_worker import nav2_command


class LiveRobot:
    def __init__(self, cfg, *, local=False, check_only=False):
        self.check_only = check_only
        self.nav = None
        self.saved_nav = None
        self.resume_after_fire = False
        self.entry_token = None
        self.fire_spec = cfg.get('fire_start')
        self.prepared_arm = None
        self.return_map_requested = False
        self.local = local
        self.host = cfg['robot_host']

    def __enter__(self):
        if self.local:
            return self
        self.directory = tempfile.TemporaryDirectory(prefix='limo-door-bt-')
        self.socket = str(Path(self.directory.name) / 'ssh')
        try:
            subprocess.run(['ssh', '-M', '-S', self.socket, '-o', 'ConnectTimeout=10',
                            '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=3',
                            '-fN', self.host], check=True)
        except BaseException:
            self.directory.cleanup()
            raise
        return self

    def __exit__(self, *_):
        try:
            if self.prepared_arm is not None:
                self.close_arm(self.prepared_arm)
                self.prepared_arm = None
            if self.saved_nav is not None:
                proc=self.saved_nav
                try:
                    proc.stdin.close()
                    proc.wait(timeout=23)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    proc.wait(timeout=22)
                finally:
                    proc.stdout.close()
            if self.nav is not None:
                self.nav.stdin.close()
                try:
                    self.nav.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    self.nav.terminate()
                    self.nav.wait(timeout=8)
                finally:
                    self.nav.stdout.close()
        finally:
            self.close_transport()

    def close_transport(self):
        if self.local:
            return
        subprocess.run(['ssh', '-S', self.socket, '-O', 'exit', self.host], capture_output=True)
        self.directory.cleanup()

    def worker_argv(self, command):
        shell = ('source /opt/ros/humble/setup.bash && source ~/wego_ws/install/setup.bash && '
                 'export ROS_LOCALHOST_ONLY=1 && exec /usr/bin/python3 -s -u ' + command)
        return ['bash', '-c', shell] if self.local else [
            'ssh', '-T', '-o', 'BatchMode=yes', '-S', self.socket, self.host,
            'bash -c ' + shlex.quote(shell),
        ]

    def wait_nav(self, marker):
        for line in self.nav.stdout:
            if marker=='BT_NAV_READY_ODOM' and line.strip()=='BT_NAV_READY':
                raise RuntimeError('기존 서버가 실행 중입니다. 터미널 3에서 Ctrl+C 후 bash ~/door_bt/start_nav.sh 실행')
            if line.strip() == marker:
                return
            print(line, end='', flush=True)
        raise RuntimeError(f'Nav2 서버 연결 종료 ({marker})')

    def motion(self, op, values, arm=None):
        if self.nav is None:
            self.connect_nav()
        if self.nav.poll() is not None:
            raise RuntimeError('Nav2 세션이 없습니다.')
        if op=='door_detour':
            if not self.local:
                raise RuntimeError('오도메트리 우회는 리모 로컬 BT에서 실행하세요.')
            self.entry_token=subprocess.check_output(
                self.worker_argv('~/go_saved_pose/localization_mode.py entry'),
                timeout=11,text=True).strip()
            if len(self.entry_token)!=24 or any(c not in '0123456789abcdef' for c in self.entry_token):
                raise RuntimeError('외벽 전환 준비 실패')
            print('우회전 후 15cm 진행 시 외벽 추정 병행',flush=True)
        cmd = ['turn_reverse'] if op == 'turn_reverse' else nav2_command(op, values)[3:]
        if arm is not None:
            cmd = {'with_pose': cmd}
        self.nav.stdin.write(json.dumps(cmd) + '\n')
        self.nav.stdin.flush()
        # Plan only. GO still requires a successful backup and BT_NAV_START.
        if op=='pre_detour_backup' and self.local and self.fire_spec:
            if self.prepared_arm is not None:
                raise RuntimeError('이전 준비자세 계획이 남아 있습니다.')
            self.prepared_arm = self.start_arm(self.fire_spec)
        if arm is not None:
            self.wait_nav('BT_NAV_START')
            arm.stdin.write('GO\n')
            arm.stdin.flush()
        self.wait_nav('BT_NAV_DONE')

    @staticmethod
    def pose_reply(arm, marker):
        for line in arm.stdout:
            if line.strip() == marker:
                return
            print(line, end='', flush=True)
        raise RuntimeError(f'OMX 준비자세 실패 ({marker})')

    def start_arm(self, spec):
        path, kind = spec['argv'][1:]
        argv = self.worker_argv('"$HOME"/' + shlex.quote(path.removeprefix('~/')) + ' ' + shlex.quote(kind))
        return subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                               text=True, start_new_session=True)

    @staticmethod
    def close_arm(arm):
        arm.stdin.close()
        try:
            arm.wait(timeout=10)
        except subprocess.TimeoutExpired:
            arm.terminate()
            arm.wait(timeout=5)
        finally:
            arm.stdout.close()

    def pose(self, spec, motion=None):
        # Only the detour is paired. Door pose always starts after arrival.
        if motion is not None and self.nav is None:
            self.connect_nav()
        if motion and spec == self.fire_spec and self.prepared_arm is not None:
            arm, self.prepared_arm = self.prepared_arm, None
        else:
            arm = self.start_arm(spec)
        try:
            self.pose_reply(arm, 'POSE_READY')
            if motion is None:
                arm.stdin.write('GO\n')
                arm.stdin.flush()
                self.pose_reply(arm, 'POSE_DONE')
            else:
                with ThreadPoolExecutor(max_workers=2) as pool:
                    jobs = [pool.submit(self.motion, *motion, arm),
                            pool.submit(self.pose_reply, arm, 'POSE_DONE')]
                    try:
                        done, _ = wait(jobs, return_when=FIRST_EXCEPTION)
                        for job in done:
                            job.result()
                    except BaseException:
                        # Both the Nav2 session and the Jazzy action client
                        # cancel their own active goal when their input closes.
                        if self.nav is not None:
                            self.nav.stdin.close()
                        arm.stdin.close()
                        raise
            if arm.wait():
                raise RuntimeError('OMX pose client exited with an error')
        finally:
            self.close_arm(arm)

    def remote(self, op, arg):
        source = Path(__file__).with_name('robot_worker.py').read_text()
        argv = self.worker_argv(shlex.join(['-c', source, json.dumps([op, arg])]))
        process = subprocess.Popen(argv, stdin=subprocess.PIPE, start_new_session=True)
        try:
            if process.wait() != 0:
                raise RuntimeError(f'리모 단계 실패: {op}')
        finally:
            # EOF also asks the remote worker to cancel its owned work.
            process.stdin.close()
            if process.poll() is None:
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=5)

    def check_live(self, cfg):
        if self.local:
            self.remote('check_inputs', None)
        self.remote('check', cfg)
        self.joint1_torque(None)

    def require_map(self):
        subprocess.run(self.worker_argv('~/go_saved_pose/localization_mode.py map'),
                       check=True,timeout=12)

    def connect_nav(self,check_map=True):
        if check_map:
            self.require_map()
        argv = self.worker_argv('~/door_bt/nav_link.py --connect')
        self.nav = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    text=True, start_new_session=True)
        self.wait_nav('BT_NAV_READY_ODOM')

    def move_to_candle2(self):
        if not self.local:
            raise RuntimeError('초 2번 이동은 리모 로컬 BT 전용입니다.')
        if self.nav is not None:
            self.nav.stdin.write('FINISH_ENTRY\n')
            self.nav.stdin.flush()
            self.wait_nav('ENTRY_RELEASED')
            self.nav.wait(timeout=8)
        if self.entry_token:
            print('방 입구 정지. 외벽 위치 확인 대기',flush=True)
            subprocess.run(self.worker_argv('~/go_saved_pose/localization_mode.py await-entry --entry-token '+self.entry_token),
                           check=True,timeout=33)
        self.task('move_to_candle2')

    def check_finish(self):
        import sys
        if not self.local or not sys.stdin.isatty():
            raise RuntimeError('전체 BT는 리모 대화형 터미널에서 실행하세요.')
        for folder, files in (
            ('omx_models/OMX_Fire_ACT_090000_LIMO', ('run_hybrid.sh','run_hybrid.py')),
            ('omx_models/FT79_031000', ('omx.sh','return_ft79.py','fixed_doll.py')),
            ('maps/stops_1213', ('waypoints.yaml','map.pgm')),
            ('go_saved_pose', ('run.sh','go.py','return_odom.py','nav_session.py','nav_goal.launch.py','candle2_work.yaml','candle2_exterior.csv','doll_wall_reference.yaml','search_nav2.yaml')),
        ):
            for name in files:
                path = Path.home()/folder/name
                if not path.is_file():
                    raise RuntimeError(f'작업 파일 없음 {path}')

    def saved_move(self, name):
        target={'move_to_candle2':'candle2','move_to_doll':'doll','return_to_start':'start'}[name]
        resume_doll = target == 'doll' and self.resume_after_fire
        if target == 'candle2' or resume_doll:
            if self.saved_nav is not None:
                raise RuntimeError('이동 세션 중복 실행')
            self.resume_after_fire = False
            self.saved_nav=subprocess.Popen(
                ['bash','run.sh','--target',target,'--bt-'+target,'--live','--bt-session'],
                cwd=Path.home()/'go_saved_pose',stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                text=True,errors='replace')
        else:
            if self.saved_nav is None or self.saved_nav.poll() is not None:
                raise RuntimeError('일반 Nav2 세션 종료. 이동 중단')
            self.saved_nav.stdin.write(target.upper()+'\n')
            self.saved_nav.stdin.flush()
        marker='SAVED_DONE '+target
        aligned=False
        clearance_stopped=False
        for line in self.saved_nav.stdout:
            if line.strip()==marker:
                if not aligned and not (target=='doll' and clearance_stopped):
                    raise RuntimeError('정밀 정지 미확인')
                return
            print(line,end='',flush=True)
            if line.startswith('정밀 정지 확인 '):
                aligned=True
            if target=='doll' and line.strip()=='SAVED_STOP doll clearance':
                clearance_stopped=True
                print('인형 이동 공간 부족으로 이동 단계 종료. 인형 홈·잡기 단계로 진행.',flush=True)
        raise RuntimeError(f'{name} 완료 전 일반 Nav2 세션 종료')

    def task(self, name):
        if not self.local or self.check_only:
            raise RuntimeError('실물 작업은 리모 로컬 BT 전용입니다.')
        if name in ('move_to_candle2','move_to_doll') or (
                name=='return_to_start' and self.saved_nav is not None):
            return self.saved_move(name)
        if not self.return_map_requested and name in ('doll_home','grasp_doll'):
            # Ask the TF owner while the wall observation is still current.
            # The same owner must accept new scans again after turning.
            self.require_map()
            self.return_map_requested = True
        home = Path.home()
        fire = home/'omx_models/OMX_Fire_ACT_090000_LIMO'
        doll = home/'omx_models/FT79_031000'
        folder, args, marker = {
            'return_to_start': (home/'go_saved_pose', ['run.sh','--live','--bt-return','--after-doll'], '출발선 복귀 완료 '),
            'extinguish': (fire, ['run_hybrid.sh','--live'], '그리퍼 열림 확인.'),
            'doll_home': (doll, ['omx.sh','home'], 'HOME OK'),
            'grasp_doll': (doll, ['omx.sh','fixed'], 'DOLL MOTION COMPLETE'),
        }[name]
        # Keep the terminal as stdin and share its foreground process group for Ctrl+C.
        complete = False
        with subprocess.Popen(['bash', *args], cwd=folder, stdout=subprocess.PIPE,
                              text=True, errors='replace') as proc:
            for line in proc.stdout:
                print(line, end='', flush=True)
                if line.startswith(marker):
                    complete = True
            status = proc.wait()
        if status or not complete:
            raise RuntimeError(f'{name} 완료 확인 실패 (종료 코드 {status}, 완료 문구 {complete})')

    def stop_default_navigation(self):
        source = Path(__file__).with_name('bt_support.py').read_text()
        self.remote('stop_legacy_nav2', source)

    def drive_on_heading(self, spec):
        self.motion('drive', spec)

    def turn_reverse(self):
        self.motion('turn_reverse', None)

    def command(self, name, spec):
        self.remote('command', spec)

    def joint1_torque(self, enabled):
        source = Path(__file__).with_name('joint1_torque.py').read_text()
        mode = 'check' if enabled is None else ('on' if enabled else 'off')
        self.remote('joint1_torque', {'source': source, 'mode': mode})

    def detour(self, poses, goal):
        self.motion('detour', {'route': poses, 'goal': goal})

    def navigate(self, pose):
        self.motion('navigate', pose)
