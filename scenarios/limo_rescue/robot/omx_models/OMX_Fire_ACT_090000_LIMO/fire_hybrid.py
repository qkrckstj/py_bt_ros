"""Replay the fixed approach, close in place, lift, face forward, then hand off."""
import json
from pathlib import Path
import numpy as np
from grip_guard import CLOSED, check_arm


TURN_SPEED_DEG = 24.0


class FireHybrid:
    phases = ('approach1', 'approach2', 'approach3', 'close', 'lift', 'turn', 'ACT')

    def __init__(self):
        data = json.loads(Path(__file__).with_name('fire_approach.json').read_text())
        self.approach = [np.radians(group) for group in data['approach']]
        self.lift = np.radians(data['lift'])
        self.index = 0
        self.handoff = False

    @property
    def phase(self):
        return self.phases[self.index]

    def completed(self):
        self.handoff = self.phase == 'turn'
        if self.phase != 'ACT':
            self.index += 1

    def check_arrival(self, q, previous):
        if self.phase in ('close', 'lift', 'turn') or self.handoff:
            check_arm(previous,q,5,'도착 오차')
        if self.phase == 'close' and q[5] < np.radians(30):
            raise SystemExit('Expected an open gripper')
        if (self.phase in ('lift','turn') or self.handoff) and q[5] >= np.radians(25):
            raise SystemExit(f'gripper_joint_1 열림 {np.degrees(q[5]):.2f}°')
        if self.handoff and abs(q[0]) > np.radians(2):
            raise SystemExit(f'joint1 정면 오차 {np.degrees(q[0]):+.2f}°')

    def plan(self, q, lo, hi, planner, *, confirmed=False):
        if self.index < 3:
            targets = self.approach[self.index]
        else:
            if self.phase == 'ACT':
                raise RuntimeError('ACT requires a fresh observation')
            goal = q.copy()
            goal[5] = CLOSED
            if self.phase == 'lift':
                if not confirmed:
                    raise SystemExit("Fresh grip check required")
                goal[1:5] = self.lift
            elif self.phase == 'turn':
                if not 165 <= np.degrees(q[0]) <= 189:
                    raise SystemExit('Unexpected starting angle for turn')
                goal[0] = 0.0
            if self.phase in ('lift','turn'):
                # Keep the existing closed command. Check the arm sweep with
                # the actual grasp width, without treating the object as empty.
                end = goal.copy()
                end[5] = q[5]
                if 'FIRE_LINE_OK' not in planner(np.degrees(q).tolist(),np.degrees(end).tolist(),line_only=True):
                    raise SystemExit('Arm path not verified')
            start = q.copy()
            if self.phase != 'close':
                start[5] = CLOSED
            speed = TURN_SPEED_DEG if self.phase == "turn" else 12.0
            count = max(2, int(np.ceil(np.max(np.abs(np.degrees(goal-start)))*1.5*15/speed)))
            t = np.linspace(0.,1.,count+1)[1:,None]
            targets = start + (goal-start)*(t*t*(3-2*t))
            targets[-1] = goal
        if not np.isfinite(targets).all() or np.any(targets < lo) or np.any(targets > hi):
            raise SystemExit('Replay exceeds action limits')
        return targets
