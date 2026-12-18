"""Private, geometry-only MoveIt worker. A failed check is terminal."""
from pathlib import Path
import math
import tempfile
import subprocess
import select
import os
import time


class LineChecks:
    def __init__(self, urdf, srdf):
        base = Path(__file__).parent
        self.log = tempfile.TemporaryFile()
        self.checked = set()
        self.proc = subprocess.Popen(
            [str(base/'build/omx_lines'), urdf, srdf],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log, bufsize=0)

    def __call__(self, a, b):
        if len(a)!=6 or len(b)!=6 or not all(map(math.isfinite, a+b)):
            raise ValueError('invalid check request')
        key = tuple(a+b)
        if key in self.checked:
            return
        if self.proc.poll() is not None:
            raise RuntimeError('OMX geometry worker exited')
        self.proc.stdin.write((' '.join(map(str,key))+'\n').encode())
        end = time.monotonic()+30
        buf = b''
        while True:
            if not select.select([self.proc.stdout],[],[],max(0,end-time.monotonic()))[0]:
                raise RuntimeError('OMX geometry check timed out')
            data = os.read(self.proc.stdout.fileno(),4096)
            if not data:
                detail = os.pread(self.log.fileno(), 4096, 0).decode(errors='replace')[-320:]
                raise RuntimeError(f'OMX trajectory rejected: {a} -> {b} {detail}')
            buf += data
            while b'\n' in buf:
                line,buf = buf.split(b'\n',1)
                if line == b'FIRE_LINE_OK':
                    self.checked.add(key)
                    return
            if time.monotonic() >= end:
                raise RuntimeError('OMX geometry check timed out')

    def close(self):
        self.proc.stdin.close()
        try:
            self.proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        self.proc.stdout.close()
        self.log.close()
