"""Start one passive monitor for the LIMO SSH terminal on this desktop."""
import ipaddress
import json
import os
from pathlib import Path
import re
import selectors
import subprocess as sp
import sys
import time

HERE=Path(__file__).resolve().parent
def terminal_hosts():
    hosts=set()
    for f in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            if f.stat().st_uid!=os.getuid():continue
            argv=f.read_bytes().decode(errors='replace').split('\0')
            if Path(argv[0]).name!='ssh' or 'HostKeyAlias=door-limo' in argv:continue
            for token in argv[1:]:
                if re.fullmatch(r'wego@[0-9.]+',token) and ipaddress.ip_address(token[5:]).is_private:
                    hosts.add(token)
        except (OSError,ValueError):pass
    return hosts
def stop(p):
    if p and p.poll() is None:
        p.terminate()
        try:p.wait(timeout=3)
        except sp.TimeoutExpired:p.kill();p.wait()

def connect(host):
    return sp.Popen(['ssh','-T','-n','-o','BatchMode=yes','-o','ForwardAgent=no',
        '-o','ClearAllForwardings=yes','-o','ConnectTimeout=5','-o','ServerAliveInterval=4',
        '-o','ServerAliveCountMax=2','-o','StrictHostKeyChecking=yes','-o','HostKeyAlias=door-limo',
        '-o','UserKnownHostsFile='+str(HERE/'known_hosts'),host,
        'bash "$HOME/door_bt/monitor_stream.sh"'],stdout=sp.PIPE,bufsize=0)

def main():
    view=None
    run=None
    last=0
    while True:
        hosts=terminal_hosts()
        if not hosts:
            time.sleep(2)
            continue
        for host in sorted(hosts):
            link=connect(host)
            try:
                with selectors.DefaultSelector() as sel:
                    sel.register(link.stdout, selectors.EVENT_READ)
                    buf=b''
                    check=time.monotonic()+4
                    while True:
                        if time.monotonic()>check:
                            if host not in terminal_hosts() and time.monotonic()-last>8:break
                            check=time.monotonic()+4
                        if not sel.select(1):continue
                        chunk=os.read(link.stdout.fileno(),65536)
                        if not chunk:break
                        buf+=chunk
                        while b'\n' in buf:
                            line,buf=buf.split(b'\n',1)
                            try:d=json.loads(line)
                            except ValueError:continue
                            if 'bt' not in d:continue
                            cur=d['bt']['run']
                            if cur!=run:
                                if view and view.poll() is None:
                                    view.stdin.close()
                                    try:view.wait(timeout=3)
                                    except sp.TimeoutExpired:stop(view)
                                run=cur
                                print('Viewing',run,host,flush=True)
                                view=sp.Popen([sys.executable,'-u',str(HERE/'viewer.py')],stdin=sp.PIPE)
                            if view.poll() is None:
                                try:
                                    view.stdin.write(line+b'\n')
                                    view.stdin.flush()
                                except (OSError,ValueError):pass
                            last=time.monotonic()
            finally:
                stop(link)
        time.sleep(2)

if __name__=='__main__':main()
