"""One local BT client at a time, using the original Nav2 session protocol."""
import fcntl
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys

folder = Path.home()/'.cache/door_bt'
path = str(folder / ('nav-' + str(int(os.environ.get('ROS_DOMAIN_ID','0'))) + '.sock'))

def client():
    lock=open(path+".client","a")
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    with socket.socket(socket.AF_UNIX) as s:
        s.connect(path)
        while True:
            for src in select.select([s,sys.stdin],[],[])[0]:
                data=os.read(src.fileno(),65536)
                if not data:return
                if src==s:
                    sys.stdout.buffer.write(data)
                    sys.stdout.buffer.flush()
                else:
                    s.sendall(data)

def relay(proc, s):
    # The worker has become ready already. Never enqueue a request for a later connection.
    s.sendall(b'BT_NAV_READY_ODOM\n')
    busy=False
    pending=b''
    while True:
        for src in select.select([proc.stdout,s],[],[])[0]:
            if src==s:
                data=s.recv(65536)
                if not data:
                    if busy:raise RuntimeError('BT disconnected during motion')
                    return
                if busy:raise RuntimeError('Unexpected pipelined command')
                if data==b'FINISH_ENTRY\n':
                    s.sendall(b'ENTRY_RELEASED\n')
                    return True
                busy=True
                proc.stdin.write(data)
                proc.stdin.flush()
            else:
                data=os.read(proc.stdout.fileno(),65536)
                if not data:raise RuntimeError('Nav2 session closed')
                pending+=data
                while b'\n' in pending:
                    line,pending=pending.split(b'\n',1)
                    print(line.decode(errors='replace'),flush=True)
                    if line==b'BT_NAV_DONE':busy=False
                    s.sendall(line+b'\n')

def serve():
    folder.mkdir(mode=0o700,parents=True,exist_ok=True)
    lock=open(path+'.lock','a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    Path(path).unlink(missing_ok=True)
    cmd=[sys.executable,'-su',str(Path.home()/'nav2_turn_reverse/nav2_motion.py'),'--bt-session','--warm-odom']
    if os.environ.get('DOOR_LINK_TEST')=='1':
        cmd+=['--cmd-topic','/door_nav2/check_cmd_vel']
    else:
        cmd+=['--cmd-topic','/door_nav/velocity']
    p=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,start_new_session=True,bufsize=0)
    try:
        for line in p.stdout:
            if line.strip()==b'BT_NAV_READY':break
            print(line.decode(errors='replace').rstrip(),flush=True)
        else:raise RuntimeError('Nav2 startup failed')
        with socket.socket(socket.AF_UNIX) as server:
            server.bind(path);os.chmod(path,0o600);server.listen(1)
            print('BT_NAV_READY',flush=True)
            while True:
                for src in select.select([server,p.stdout],[],[])[0]:
                    if src==p.stdout:
                        line=p.stdout.readline()
                        if not line:raise RuntimeError('Nav2 server stopped')
                        print(line.decode(errors='replace'),flush=True)
                        continue
                    s,_=server.accept()
                    with s:
                        print('BT connected',flush=True)
                        relay(p,s)  # Disconnect the BT client, keep the stack alive.
                        print('BT_NAV_READY',flush=True)
    finally:
        Path(path).unlink(missing_ok=True)
        p.stdin.close()
        try:p.wait(timeout=13)
        except subprocess.TimeoutExpired:
            p.terminate()
            p.wait(timeout=10)

if __name__=='__main__':
    signal.signal(signal.SIGTERM,signal.default_int_handler)
    signal.signal(signal.SIGHUP,signal.default_int_handler)
    try:
        if sys.argv[1:]==['--server']:serve()
        elif sys.argv[1:]==['--connect']:client()
        else:raise SystemExit('Use --connect or --server')
    except KeyboardInterrupt:pass
    except (RuntimeError,OSError) as exc:
        print('Nav2 연결 종료:',exc,'/ bash ~/door_bt/start_nav.sh',file=sys.stderr)
        sys.exit(1)
