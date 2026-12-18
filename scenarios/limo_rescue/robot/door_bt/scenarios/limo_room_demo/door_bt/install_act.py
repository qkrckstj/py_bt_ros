"""Build a BT-only 2x timing variant from the reviewed door ACT runner on LIMO."""
import hashlib
from pathlib import Path
from arm_pose import SPEED

ROOT = Path.home() / 'omx_models/OMX_Door_Grasp_ACT_038000_LIMO'


def reviewed(filename, digest):
    data = (ROOT / filename).read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise RuntimeError(f'{filename} changed; review the ACT timing before deployment')
    return data.decode()


def build():
    py = reviewed('run_checked.py', '703fa0e8fa0b5c355a6b4840aeb5c677c40f9faa7548cb0974e4c28eb09eee29')
    sh = reviewed('run_checked.sh', '351842d59563ce2e0d0c3526a37dac237d8f60a55aef245c0799ec758f3d0782')
    py = py.replace('frame_seconds = 1.0 / 15', f'frame_seconds = 1.0 / {15*SPEED/12}')
    py = py.replace('max_joint_speed = math.radians(12)', f'max_joint_speed = math.radians({SPEED})')
    # The original observation could precede the previous action's completion
    # by up to 600 ms. Require a new image AND a new joint reading each time.
    py = py.replace('def observe():', 'def observe(after=0.0):')
    py = py.replace('if abs(ts - tc) < 0.25 and', 'if min(ts, tc) > after and abs(ts - tc) < 0.25 and')
    py = py.replace('        q, rgb, stamp = observe()', '''        after_limit = after
        q, rgb, stamp = observe(after_limit)
        after = stamp''')
    py = py.replace('previous = None', """from door_guard import DoorGuard, record
guard = DoorGuard()
after = 0.0
previous = None""", 1)
    begin = py.index('            if np.degrees(previous[-1]) <= 3:')
    end = py.index('        if np.max(np.abs(np.degrees(targets[0', begin)
    py = py[:begin]+"""        targets = np.clip(predict_plan(q, rgb), lo, hi)
        record(trial, i, q, observed_at=stamp, after=after_limit, predicted_deg=np.degrees(targets).tolist())
""" + py[end:]
    py = py.replace('        start = q.copy()', """        try:
            targets = guard.filter(q, targets)
        except RuntimeError as exc:
            record(trial, i, q, stopped=str(exc))
            raise SystemExit(str(exc))
        record(trial, i, q, sent_deg=np.degrees(targets).tolist(), close=guard.closed, reason=guard.reason)
        if not len(targets):
            print(f"Holding position: {guard.reason}", flush=True)
            time.sleep(0.12)
            continue
        if guard.closed:
            print("Door: hold arm and close once", flush=True)
        start = q.copy()""", 1)
    py = py.replace('        previous = targets[-1]', """        previous = targets[-1]
        after = time.time()
        if guard.closed:
            actual, _, observed = observe(after)
            actual[0] -= base_offset
            record(trial, i, actual, final=True)
            if np.max(np.abs(np.degrees(actual[:5]-previous[:5]))) > 8:
                raise SystemExit('Door arm tracking error at closure')
            guard.check_close(actual)
            print('Close command completed, measured gripper degrees:', round(np.degrees(actual[-1]),1), flush=True)
            break
    else:
        raise SystemExit('Door approach exhausted without closing')""", 1)
    py = py.replace('            print("Trial time limit reached", flush=True)\n            break',
                    '            raise SystemExit("Trial time limit reached")')
    if not all(token in py for token in ('guard.filter(q, targets)', 'guard.check_close(actual)',
                                        'observe(after_limit)', 'min(ts, tc) > after')):
        raise RuntimeError('Door guard patch failed')
    compile(py, 'run_checked_bt.py', 'exec')
    sh = sh.replace('/run_checked.py', '/run_checked_bt.py')
    guard = Path(__file__).with_name('door_guard.py').read_text()
    compile(guard, 'door_guard.py', 'exec')
    for name, text in [('door_guard.py', guard), ('run_checked_bt.py', py), ('run_checked_bt.sh', sh)]:
        path = ROOT / name
        tmp = path.with_suffix(path.suffix+'.new')
        tmp.write_text(text)
        tmp.replace(path)


if __name__ == '__main__':
    build()
