"""Double non-turn timing, preserving the existing rotation profile."""
import math
import numpy as np

TURN_SPEED_DEG = 72.
GRIP_SPEED_DEG = 48.

def trajectory_points(start, targets, lower, upper, *, phase):
    factor = {'turn':3., 'close':4., 'open':4.}.get(phase,2.)
    # The source trajectories use 15 Hz and peaks of 24 (turn) or 12 deg/s.
    limits = np.full(6,12. if phase == 'turn' else 24.)
    if phase == 'turn':
        limits[0] = TURN_SPEED_DEG
    if phase in ('close','open'):
        limits[5] = GRIP_SPEED_DEG
    points = []
    elapsed_ns = 0
    previous = start
    for target in targets:
        position = np.clip(target,lower,upper)
        seconds = max(1./(15*factor),float(np.max(np.abs(np.degrees(position-previous))/limits)))
        elapsed_ns += math.ceil(seconds * 1_000_000_000)
        sec, nanosec = divmod(elapsed_ns, 1_000_000_000)
        points.append({'positions':position.tolist(),'time_from_start':{'sec':sec,'nanosec':nanosec}})
        previous = position
    return points,elapsed_ns/1e9
