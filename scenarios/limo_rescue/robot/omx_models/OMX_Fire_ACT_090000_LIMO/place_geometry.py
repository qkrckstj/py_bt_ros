"""OMX-F planar kinematics in metres and radians at end_effector_link."""
import math as m
import numpy as np
from grip_guard import CLOSED

L = m.hypot(.0415, .11315)
U = m.atan2(.11315, .0415)


def tip(q):
    _, a, b, c, r, _ = q
    p = a+b+c
    h = -.0016*m.sin(r)
    return (L*m.cos(U-a)+.162*m.cos(a+b)+.12063*m.cos(p)+h*m.sin(p),
            .0975+L*m.sin(U-a)-.162*m.sin(a+b)-.12063*m.sin(p)+h*m.cos(p))


def pose(q, x, z, pitch):
    h = -.0016*m.sin(q[4])
    X = x-.12063*m.cos(pitch)-h*m.sin(pitch)
    Z = z-.0975+.12063*m.sin(pitch)-h*m.cos(pitch)
    cosine = (X*X+Z*Z-L*L-.162**2)/(2*L*.162)
    if not -1 < cosine < 1:
        raise SystemExit("Place target unreachable")
    el = m.acos(cosine)
    a = U-m.atan2(Z,X)-m.atan2(.162*m.sin(el),L+.162*m.cos(el))
    b = el-U
    return np.array([q[0],a,b,pitch-a-b,q[4],q[5]])


class Placement:
    phases = ('place', 'open')

    def __init__(self, grasp, front):
        self.x = tip(front)[0]+.03
        self.z = tip(grasp)[1]+.02
        self.pitch = sum(front[1:4])-m.radians(5)
        if self.z >= tip(front)[1]:
            raise SystemExit('Invalid placement height')

    def check_release(self,q):
        x,z = tip(q)
        print('놓기 오차 전후 %+.1f mm, 높이 %+.1f mm' % ((x-self.x)*1000,(z-self.z)*1000))
        if not m.radians(4) <= q[5] < m.radians(25):
            raise SystemExit('파지 상태 이상. 그리퍼 열기 취소')

    def plan(self, phase, q, lo, hi, planner):
        if phase == 'place':
            # Check all three lines with measured grip width, then stream one goal.
            current = q.copy()
            parts = []
            for segment in ('wrist_up','forward','lower'):
                part = self.plan(segment, current, lo, hi, planner)
                parts.append(part)
                current[:5] = part[-1,:5]
            return np.concatenate(parts)
        if phase != "open" and (abs(q[0]) > m.radians(2) or not m.radians(4) <= q[5] < m.radians(25)):
            raise SystemExit('Check forward angle and grip before placing')
        start = q.copy()
        goal = q.copy()
        if phase == 'wrist_up':
            goal[3] -= m.radians(5)
        elif phase in ('forward','lower'):
            z = self.z if phase == 'lower' else tip(q)[1]
            if phase == 'lower' and z >= tip(q)[1]:
                raise SystemExit('Object already below target')
            goal = pose(q, self.x, z, self.pitch)
        elif phase == 'open':
            self.check_release(q)
            goal[5] = m.radians(40.42)
        else:
            raise ValueError(phase)
        if not np.isfinite(goal).all() or np.any(goal < lo) or np.any(goal > hi):
            raise SystemExit('Placement exceeds joint limits')
        try:
            checked = planner(np.degrees(q).tolist(),np.degrees(goal).tolist(),line_only=True,release_only=(phase == 'open'))
        except SystemExit as exc:
            if phase == 'open':
                raise SystemExit(f'그리퍼 열기 경로 검사 실패. 위치와 높이 확인 필요. {exc}') from exc
            raise
        if 'FIRE_LINE_OK' not in checked:
            raise SystemExit('Placement path rejected')
        if phase != 'open':
            # Maintain the closed command while checking geometry at measured width.
            start[5] = goal[5] = CLOSED
        speed = 6 if phase == 'lower' else 12
        n = max(10,m.ceil(1.5*max(abs(np.degrees(goal-start)))*15/speed))
        t = np.linspace(0.,1.,n+1)[1:,None]
        return start+(goal-start)*(t*t*(3-2*t))
