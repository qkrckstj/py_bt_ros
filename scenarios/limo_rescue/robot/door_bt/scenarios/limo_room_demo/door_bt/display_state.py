"""Best-effort snapshots. No ROS, SSH or GUI dependencies in the control loop."""
import json
import os
from pathlib import Path
import sys
import time

STATE = Path.home()/'.cache/door_bt/view.json'

class StatusFeed:
    def __init__(self, names, cfg, preview):
        self.start = time.monotonic()
        self.data = dict(run=f'{os.getpid()}-{time.time_ns()}', pid=os.getpid(),
                         preview=preview, state='running', steps={k:'pending' for k in names},
                         goal=cfg['door_goal'], distance=cfg['approach']['distance_m'])
        self.write()

    def write(self):
        try:
            STATE.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            tmp = STATE.with_suffix(f'.{os.getpid()}.tmp')
            tmp.write_text(json.dumps(dict(self.data, start=self.start, updated=time.monotonic())))
            tmp.replace(STATE)
        except OSError as exc:
            print('BT 화면 기록 실패', exc, file=sys.stderr)

    def mark(self, name, value):
        self.data['steps'][name] = value
        self.write()

    def finish(self, state):
        self.data['state'] = state
        for name, value in self.data['steps'].items():
            if value == 'running':
                self.data['steps'][name] = state
        self.write()
