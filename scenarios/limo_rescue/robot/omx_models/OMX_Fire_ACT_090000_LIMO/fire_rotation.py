"""Trim previously traversed joint1 motion from closed-gripper ACT predictions."""
import math
import numpy as np


class GraspRotation:
    # Angles are in radians. Ignore encoder noise when establishing direction.
    ONSET = math.radians(3)
    REVERSE = math.radians(0.5)

    def __init__(self):
        self.origin = None
        self.direction = 0
        self.releasing = False

    def select(self, q, proposed, closed):
        """Keep whole model rows. Never extrapolate or synthesize a turn."""
        if not closed or self.releasing:
            return proposed
        if self.origin is None:
            self.origin = float(q[0])
        travel = float(q[0]) - self.origin
        if not self.direction and abs(travel) >= self.ONSET:
            self.direction = 1 if travel > 0 else -1

        # Once the policy starts opening the gripper, allow the release and
        # subsequent retreat. Gripper closure alone does not prove a grasp.
        opening = np.flatnonzero(proposed[:, 5] >= math.radians(20))
        end = int(opening[0]) if opening.size else len(proposed)
        if not self.direction:
            if opening.size:
                self.releasing = True
            return proposed

        # Use measured joint1 as the seam. Suppress a backwards prefix until
        # the prediction catches up. Do not bridge a later reversal by
        # jumping over intermediate poses.
        progress = self.direction * (proposed[:end, 0] - q[0])
        first = 0
        if end and progress[0] < -self.REVERSE:
            caught_up = np.flatnonzero(progress >= 0)
            if not caught_up.size:
                return proposed[:0]
            first = int(caught_up[0])
        peak = 0.0
        for i in range(first, end):
            if progress[i] < peak - self.REVERSE:
                return proposed[first:i]
            peak = max(peak, progress[i])
        if opening.size:
            self.releasing = True
        return proposed[first:]
