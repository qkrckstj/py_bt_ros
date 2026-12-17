"""Class-aware image confirmation and association to configured city tasks."""
import math

THRESHOLDS = {'small_rubble': .35, 'large_rubble': .65, 'fallen_tree': .35}
TASK_KIND = {'small_rubble': 'small_debris', 'large_rubble': 'large_debris',
             'fallen_tree': 'fallen_tree', 'fire':'fire', 'electrical_box':'power_box',
             'hydrant':'hydrant', 'sinkhole':'cordon'}


def overlap(a, b):
    shared = max(0, min(a[2], b[2])-max(a[0], b[0])) * max(0, min(a[3], b[3])-max(a[1], b[1]))
    return shared / max(1e-9, (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-shared)


class Confirmation:
    def __init__(self, thresholds=None):
        self.thresholds = THRESHOLDS if thresholds is None else thresholds
        self.previous = []
        self.time = -1.

    def update(self, stamp, boxes):
        current = [(kind, box) for kind, box, score in boxes if score >= self.thresholds[kind]]
        confirmed = [(kind, box) for kind, box in current if 0 < stamp-self.time <= 1.2
                     and any(kind == old and overlap(box, previous) >= .25
                             for old, previous in self.previous)]
        self.time, self.previous = stamp, current
        return confirmed


def associate(mission, kind, robot, center, *, pose=None, course=False):
    """Match the observed bearing to a nearby configured incident on the known map."""
    r = mission.robots[robot]
    if not r['ready'] or not 0 <= center <= 1:
        return None
    pose = r if pose is None else pose
    yaw = pose['yaw']
    heading = yaw + math.atan((1-2*center)*math.tan(1.25/2))
    camera = (pose['xy'][0]+.15*math.cos(yaw), pose['xy'][1]+.15*math.sin(yaw))
    task_kind = kind if course else TASK_KIND[kind]
    max_distance, max_error = (2.2, .15) if course else (7., .32)
    default_radius = {'person': .075, 'fire': .12}[kind] if course else .75
    candidates = []
    for index, task in enumerate(mission.cfg['tasks']):
        if task['kind'] != task_kind:
            continue
        for tx, ty in task.get('vision_targets', [task['xy']]):
            distance = math.dist(camera, (tx, ty))
            bearing = math.atan2(ty-camera[1], tx-camera[0])
            error = abs(math.remainder(bearing-heading, 2*math.pi))
            # The incident center can be occupied. Check the visible approach to its edge.
            radius = task.get('vision_radius_m', default_radius)
            edge = (tx-radius*math.cos(bearing), ty-radius*math.sin(bearing))
            if radius < distance < max_distance and error < max_error and mission.perception_grid.visible(camera, edge):
                candidates.append((error, distance, index))
    return min(candidates)[2] if candidates else None
