"""Local, PID-bound requests to the single TF owner. No drive interfaces."""
import argparse,fcntl,json,math,os,secrets,subprocess,sys,time
from contextlib import contextmanager
from pathlib import Path
BASE=Path.home()/'maps/stops_1213/navdoor'
CACHE=Path.home()/'.cache/door_bt'
WALL=Path.home()/'go_saved_pose/exterior.bt/wall.log'
STATE=CACHE/'localization.json'
REQ=CACHE/'localization.request'
RETRY=CACHE/'localization.retry.json'
RETRY_LOG=CACHE/'localization-retry.log'

class RetrySuperseded(RuntimeError):
    pass

@contextmanager
def request_lock():
    CACHE.mkdir(exist_ok=True,parents=True)
    with (CACHE/'localization-request.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        yield

def process_start(pid):
    try:
        return (Path('/proc')/str(pid)/'stat').read_text().rsplit(')',1)[1].split()[19]
    except (OSError,IndexError):
        return None

def retry_current(token):
    try:data=json.loads(RETRY.read_text())
    except (OSError,ValueError):return False
    if data.get('token')!=token or data.get('cancelled'):return False
    owner=data.get('owner')
    return not owner or process_start(owner[0])==owner[1]

def lock_owner():
    CACHE.mkdir(exist_ok=True,parents=True)
    lock=(CACHE/'map-owner.lock').open('a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError: raise SystemExit('다른 위치 추정이 실행 중입니다. 중복 TF 금지')
    return lock

def put(path,data):
    tmp=path.with_suffix('.tmp.'+str(os.getpid()))
    tmp.write_text(json.dumps(data,allow_nan=False))
    tmp.replace(path)

class Modes:
    def __init__(self):
        WALL.parent.mkdir(exist_ok=True,parents=True)
        self.wall=WALL.open('a',buffering=1)
        self.mode='map'
        self.entry=None
        self.pose=None
        self.still_count=0
        self.token=''
        self.last_request=''
        self.ready=0
        self.last=0
        self.stationary=0
        self.last_odom=0
        self.report()

    def report(self):
        put(STATE,dict(pid=os.getpid(),mode=self.mode,token=self.token,
                       stamp=self.last,ready=self.ready,pose=self.pose,still_count=self.still_count,
                       entry_api=1,entry_token=self.entry.token if self.entry else None,
                       stopped=(self.last_odom-self.stationary>=.6 and
                                abs(time.time()-self.last_odom)<.3)))

    def odom(self,msg,stamp):
        v=msg.twist.twist
        if (not 0<stamp-self.last_odom<.3 or math.hypot(v.linear.x,v.linear.y)>=.01
                or abs(v.angular.z)>=.03):
            self.stationary=stamp
            self.still_count=0
        self.last_odom=stamp

    def poll(self,odom=None):
        if self.entry and process_start(self.entry.owner[0])!=self.entry.owner[1]:
            if self.mode=='entry':
                self.mode='map'
                self.ready=self.last=0
            self.entry=None
            self.report()
        try:req=json.loads(REQ.read_text())
        except FileNotFoundError:return False
        now=time.time()
        if (req['pid']!=os.getpid() or req['token']==self.last_request or
            not 0<=now-req['at']<7 or req['mode'] not in ('wall','map','entry')
            or abs(now-self.last_odom)>.3 or self.last_odom-self.stationary<.6):
            return False
        if req['mode']=='entry':
            from entry_wall import Entry
            owner=req['owner']
            if odom is None or process_start(owner[0])!=owner[1]:return False
            self.entry=Entry(odom,req['token'],owner)
            self.last=0
            self.pose=None
        else:
            if req['mode']!=self.mode and not 0<now-self.last<.85:return False
            self.entry=None
        self.mode=req['mode']
        self.still_count=0
        self.token=self.last_request=req['token']
        self.ready=0
        self.report()
        return True

    def accepted(self,x,y,t,score):
        now=time.time()
        if now-self.last>.45:
            self.ready=self.still_count=0
        if self.entry and self.last_odom-self.stationary>=.6 and abs(now-self.last_odom)<.3:
            from entry_wall import near
            if self.pose and not near(self.pose,(x,y,t),.025,2):
                self.still_count=0
            self.still_count+=1
        self.ready+=1
        self.last=now
        self.pose=(x,y,t)
        if self.mode=='wall':
            print(now,x,y,t,score,file=self.wall)
        else:
            print(now,x,y,t,score,flush=True)
        self.report()

def begin_entry():
    from entry_wall import reference
    reference()
    with request_lock():
        pid=int((BASE/'tf.pid').read_text())
        state=json.loads(STATE.read_text())
        if state.get('entry_api')!=1 or state.get('pid')!=pid:
            raise RuntimeError('외벽 전환용 위치 추정기 재시작 필요')
        owner=os.getppid()
        token=secrets.token_hex(12)
        put(RETRY,dict(token=token,cancelled=True))
        put(REQ,dict(mode='entry',owner=[owner,process_start(owner)],token=token,pid=pid,at=time.time()))
    deadline=time.monotonic()+8
    while time.monotonic()<deadline:
        state=json.loads(STATE.read_text())
        if state.get('pid')==pid and state.get('entry_token')==token:
            print(token,flush=True)
            return
        time.sleep(.05)
    raise RuntimeError('우회 시작 전 정지 및 센서 확인 실패')


def await_entry(token):
    from entry_wall import near,reference
    target,_=reference()
    deadline=time.monotonic()+30
    while time.monotonic()<deadline:
        state=json.loads(STATE.read_text())
        if state.get('entry_token')!=token or state.get('pid')!=int((BASE/'tf.pid').read_text()):
            raise RuntimeError('우회 위치 추정 세션 변경')
        if (state.get('mode')=='wall' and state.get('stopped') and state.get('still_count',0)>=4
                and abs(time.time()-state['stamp'])<.45 and near(state['pose'],target,.22,12)):
            print('방 입구 외벽 추정 및 정지 확인',state['pose'],flush=True)
            return
        time.sleep(.1)
    raise RuntimeError('입구 외벽 추정 불안정. 초 2번 주행 보류')


class DollStartup:
    """Count distinct accepted observations for this request, not polling cycles."""
    def __init__(self):
        self.last = None
        self.count = 0

    def ready(self, state, now):
        stamp = state['stamp']
        if not state['ready'] or not 0 <= now-stamp <= 1.0:
            return False
        if stamp != self.last:
            if self.last is None or not 0 < stamp-self.last <= 1.0:
                self.count = 0
            self.last = stamp
            self.count += 1
        return self.count >= 4


def select_mode(mode, *, retry_token=None, doll=False):
    if mode not in ('map','wall'):raise ValueError(mode)
    # Serialize new intents so an old retry cannot overwrite a later wall request.
    with request_lock():
        if retry_token is None:
            put(RETRY,dict(token=secrets.token_hex(12),mode=mode,cancelled=True))
        elif not retry_current(retry_token):
            raise RetrySuperseded()
        pid=int((BASE/'tf.pid').read_text())
        cmd=(Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0')
        if os.fsencode(BASE/'start_map_tf.py') not in cmd:
            raise RuntimeError('기존 지도 추정 프로세스 확인 필요')
        if retry_token is not None:
            try:state=json.loads(STATE.read_text())
            except (OSError,ValueError):state={}
            if (state.get('pid')==pid and state.get('mode')==mode
                    and state.get('ready',0)>=4 and abs(state.get('stamp',0)-time.time())<.45):
                print('위치 추정 확인',mode,pid,flush=True)
                return
        token=secrets.token_hex(12)
        put(REQ,dict(mode=mode,token=token,pid=pid,at=time.time()))
    startup = DollStartup() if doll and mode == 'wall' else None
    deadline=time.monotonic()+(10 if startup else 8)
    while time.monotonic()<deadline:
        if retry_token is not None and not retry_current(retry_token):
            raise RetrySuperseded()
        try:state=json.loads(STATE.read_text())
        except FileNotFoundError:state={}
        if (state.get('pid')==pid and state.get('mode')==mode and state.get('token')==token
            and (startup.ready(state,time.time()) if startup else
                 state['ready']>=4 and abs(state['stamp']-time.time())<.45)):
            print('위치 추정 확인', '외벽' if mode=='wall' else '기존 지도',pid,flush=True)
            return
        time.sleep(.05)
    raise RuntimeError(f'{mode} 위치 추정 확인 실패. 정지 상태와 라이다 확인 필요')

def start_retry(mode):
    token=secrets.token_hex(12)
    owner=None
    pid=os.getppid()
    try:
        argv=(Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0')
        start=process_start(pid)
        if start and any(Path(os.fsdecode(arg)).name=='demo.py' for arg in argv if arg):
            owner=[pid,start]
    except OSError:
        pass
    with request_lock():
        put(RETRY,dict(token=token,mode=mode,owner=owner,cancelled=False))
    with RETRY_LOG.open('a') as log:
        worker=subprocess.Popen([sys.executable,'-su',str(Path(__file__).resolve()),
                                 mode,'--retry-token',token],stdin=subprocess.DEVNULL,
                                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    print(f'{mode} 위치 추정은 백그라운드 재시도. BT 계속 진행 '
          f'(PID {worker.pid}, 로그 {RETRY_LOG})',flush=True)

def retry_worker(mode, token):
    attempt=0
    while retry_current(token):
        try:
            select_mode(mode,retry_token=token)
            return
        except RetrySuperseded:
            return
        except (OSError,RuntimeError,ValueError,KeyError) as exc:
            attempt+=1
            print(f'{mode} 위치 추정 재시도 {attempt}: {exc}',flush=True)
        time.sleep(1.0)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('map','wall','entry','await-entry'))
    parser.add_argument('--entry-token')
    parser.add_argument('--wait',action='store_true',help='wait for acknowledged localization')
    parser.add_argument('--retry-token',help=argparse.SUPPRESS)
    args=parser.parse_args()
    if args.mode=='entry':
        begin_entry()
    elif args.mode=='await-entry':
        if not args.entry_token:parser.error('missing entry token')
        await_entry(args.entry_token)
    elif args.retry_token:
        retry_worker(args.mode,args.retry_token)
    elif args.mode=='map' and not args.wait:
        start_retry(args.mode)
    else:
        select_mode(args.mode)
