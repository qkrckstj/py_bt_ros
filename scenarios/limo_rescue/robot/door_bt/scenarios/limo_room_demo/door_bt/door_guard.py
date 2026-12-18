"""One-way door handle approach for the 038000 policy. Input angles are radians."""
import json
import math
import numpy as np

# OMX-F joint origins, in mm. Reach is horizontal distance along the joint1
# heading, relative to its axis. Height is relative to link0.
def tip_mm(q):
    _, b, c, d, e, _ = q
    pitch = b+c+d
    reach = (41.5*math.cos(b) + 113.15*math.sin(b) + 162*math.cos(b+c)
             + 120.63*math.cos(pitch) - 1.6*math.sin(e)*math.sin(pitch))
    height = (97.5 - 41.5*math.sin(b) + 113.15*math.cos(b) - 162*math.sin(b+c)
              - 120.63*math.sin(pitch) - 1.6*math.sin(e)*math.cos(pitch))
    return reach, height


def near_handle_pose(q, *, feedback=False):
    # First closures in the 29 demonstrations, with modest rounding margins.
    # This checks the pose, not the physical presence of a handle.
    x,z = tip_mm(q)
    yaw = math.remainder(math.degrees(q[0]), 360)
    return 290 <= x <= 335 and (150 if feedback else 165) <= z <= 202 and -36 <= yaw <= -23


class DoorGuard:
    def __init__(self):
        self.peak = -math.inf
        self.progress = -math.inf
        self.stalled = 0
        self.closed = False
        self.opening = math.inf
        self.reason = None

    def filter(self, measured, predicted):
        if self.closed:
            raise RuntimeError('Door close already sent')
        if not len(predicted) or not np.isfinite(predicted).all() or not np.isfinite(measured).all():
            raise RuntimeError('Invalid door observation or prediction')
        x,_ = tip_mm(measured)
        self.peak = max(self.peak, x)
        if x < self.peak-12:
            raise RuntimeError('OMX measured retreat exceeded 12 mm')
        if x > self.progress + 3:
            self.progress, self.stalled = x, 0
        else:
            self.stalled += 1
        self.reason = 'full'
        output = []
        grip = np.degrees(predicted[:,-1])
        for i, point in enumerate(predicted):
            reach,_ = tip_mm(point)
            # Reobserve while the handle is still in view. Keep small alignment
            # moves and imminent closure together rather than stopping at 4
            # points unconditionally. Never jump over a discarded waypoint.
            if output and grip[i] > 28 and max(x, self.peak) >= 240 and (
                    reach-x > 20 or (i >= 4 and self.peak-x >= 10) or i >= 8):
                self.reason = 'reobserve'
                break
            # Once closing is clear, never send later pulling or opening points.
            # A strong close or two sustained closing targets end the approach.
            if grip[i] <= 28:
                if not near_handle_pose(point):
                    raise RuntimeError('Door close outside demonstrated pose range')
                confirmed = grip[i] <= 10 or (i+1 < len(grip) and grip[i+1] <= grip[i])
                if not confirmed:
                    self.reason = 'ambiguous close'
                    break
                hold = (output[-1] if output else measured).copy()
                if not near_handle_pose(hold, feedback=not output):
                    raise RuntimeError('No stable approach pose for door close')
                hold[-1] = math.radians(3)
                output.append(hold)
                self.reason = 'close'
                self.closed = True
                break
            if reach < self.peak - 8:
                self.reason = 'retreat'
                break
            self.peak = max(self.peak,reach)
            command = point.copy()
            if grip[i] < 35:
                self.opening = min(self.opening, point[-1])
            command[-1] = min(command[-1], self.opening)
            output.append(command)
        if not self.closed and self.stalled >= 5:
            raise RuntimeError(f'Door approach stalled ({self.reason}, reach={x:.1f} mm, '
                               f'min grip prediction={grip.min():.1f} deg); no automatic retry')
        return np.asarray(output).reshape((-1,6))

    @staticmethod
    def check_close(measured):
        grip = math.degrees(measured[-1])
        if not near_handle_pose(measured, feedback=True) or not 2.5 <= grip <= 8:
            raise RuntimeError(f'Door close feedback outside expected range ({grip:.1f} deg)')


def record(trial, index, measured, **fields):
    entry = dict(index=index, measured_deg=np.degrees(measured).tolist(), tip_mm=tip_mm(measured))
    entry.update(fields)
    with (trial/'door_trace.jsonl').open('a') as log:
        print(json.dumps(entry, allow_nan=False),file=log)
