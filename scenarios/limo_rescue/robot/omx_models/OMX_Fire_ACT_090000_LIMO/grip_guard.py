"""Feedback checks for the fixed LIMO cup trajectory. Joint inputs are radians."""
import json
import time
import numpy as np

CLOSED = np.radians(-1.4)
NAMES = ('joint1','joint2','joint3','joint4','joint5','gripper_joint_1')


def differences(before, after, indices):
    a,b = np.degrees(before),np.degrees(after)
    return ', '.join(f'{NAMES[j]} {a[j]:.2f}° → {b[j]:.2f}° (Δ {b[j]-a[j]:+.2f}°)'
                     for j in indices)


def check_arm(before, after, limit, label):
    bad = np.flatnonzero(np.abs(np.degrees(after[:5]-before[:5])) > limit+1e-8)
    if len(bad):
        raise SystemExit(f'{label} {limit:g}° 초과 ' + differences(before,after,bad))


def check_wait(before, after, label):
    if not np.isfinite([before,after]).all():
        raise SystemExit(f'{label} invalid feedback')
    change = np.degrees(after[5]-before[5])
    if (not 4 <= np.degrees(after[5]) < 25 or change < -4.00000001 or change > 1.00000001):
        raise SystemExit(f'{label} 파지 상태 확인 필요 ' + differences(before,after,[5]))
    return change < -1.00000001


def log_sample(trial, phase, event, q, stamp, before=None):
    row = dict(phase=phase,event=event,time=time.time(),stamp=stamp,
               joints=NAMES,measured_deg=np.degrees(q).tolist())
    if before is not None:
        row.update(before_deg=np.degrees(before).tolist(),delta_deg=np.degrees(q-before).tolist())
    with (trial/'feedback.jsonl').open('a') as f:
        print(json.dumps(row),file=f)


def plan_checked(phase, initial, observe, plan, trial, *, previous):
    """Discard stale plans before sending any motion."""
    q = initial.copy()
    if phase == 'lift':
        check_wait(initial,initial,'파지 직후')
        time.sleep(.35)
        q, _, stamp = observe()
        log_sample(trial,phase,'grip_sample',q,stamp,initial)
        print('파지 확인', differences(initial,q,[5]),flush=True)
        check_sample(phase,initial,previous,q)
    for attempt in range(2):
        targets = plan(q,confirmed=(phase == 'lift'))
        fresh, _, stamp = observe()
        log_sample(trial,phase,'after_plan',fresh,stamp,q)
        check_sample(phase,initial,previous,fresh)
        changed = check_wait(q,fresh,phase)
        if changed and (attempt or phase == 'open'):
            raise SystemExit(f'{phase} 파지 폭 재확인 필요 '+differences(q,fresh,[5]))
        delta = np.abs(np.degrees(fresh[:5]-q[:5]))
        if not changed and max(delta) <= 1:
            return targets,fresh,stamp
        if attempt:
            raise SystemExit(f'{phase} 재계획 중에도 자세 불안정 '+differences(q,fresh,range(6)))
        print(phase,'경로 전송 보류, 안정 후 재계획',differences(q,fresh,range(6)),flush=True)
        q, stamp = settled_pose(phase,initial,previous,fresh,stamp,observe,trial)


def check_sample(phase,initial,previous,q):
    check_wait(initial,q,phase+' 누적 파지')
    check_arm(previous,q,8,phase+' 추종 오차')
    check_arm(initial,q,2,phase+' 안정화 중 변화')
    err = np.abs(q[:5]-previous[:5])-np.abs(initial[:5]-previous[:5])
    bad = np.flatnonzero(np.degrees(err) > .35)
    if len(bad) and np.max(np.abs(np.degrees(q[:5]-initial[:5]))) > 1:
        raise SystemExit(f'{phase} 목표에서 이탈 '+differences(initial,q,bad))


def settled_pose(phase, initial, previous, fresh, stamp, observe, trial):
    anchor = fresh.copy()
    stable_since = stamp
    last_stamp = stamp
    count = 1
    deadline = time.monotonic() + 5
    for _ in range(12):
        time.sleep(.18)
        q, _, ts = observe()
        if time.monotonic() > deadline:
            break
        log_sample(trial, phase, 'settle', q, ts, initial)
        if not np.isfinite(ts) or ts <= last_stamp or not -.1 <= time.time()-ts < .6:
            raise SystemExit(f'{phase} 정지 확인 피드백 지연')
        check_sample(phase,initial,previous,q)
        if ts-last_stamp > .8 or np.max(np.abs(np.degrees(q-anchor))) > .25:
            stable_since, anchor, count = ts, q.copy(), 1
        else:
            count += 1
        last_stamp = ts
        if count >= 3 and ts-stable_since >= .55:
            print(phase, '안정 확인', differences(initial,q,range(6)),flush=True)
            return q, ts
    raise SystemExit(f'{phase} 안정화 대기 초과 '+differences(initial,q,range(6)))
