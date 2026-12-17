"""Read-only Webots overlays for the active Nav2 goals and remaining routes."""
import math

# Markers stay fixed along the route as the robot advances. Reuse the same
# Webots nodes even when Nav2 replans, rather than allocating new geometry.
COUNT = 68
HIDDEN = [0., 0., -3.]


def navigation_target(robot, passing):
    if robot['nav_status'] in ('idle', 'arrived', 'work_area', 'aside'):
        return None
    if (passing and passing['robot'] == robot['id']
            and passing['version'] == robot['version']):
        return passing['point']
    return robot['target']


def route_dots(position, target, path):
    """Sample a path from the goal back to the robot, without inventing a straight path."""
    if not target or len(path) < 2 or math.dist(path[-1], target) > .18:
        return []
    nearest = min(range(len(path)), key=lambda k: math.dist(position, path[k]))
    if math.dist(position, path[nearest]) > .45:
        return []
    points = path[nearest:][::-1]
    step = max(.087, sum(map(math.dist, points, points[1:])) / COUNT)
    dots = []
    offset = step * .5
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        while offset < length and len(dots) < COUNT:
            u = offset / length
            xy = [a[0]+u*(b[0]-a[0]), a[1]+u*(b[1]-a[1])]
            if math.dist(xy, target) > .12 and math.dist(xy, position) > .16:
                dots.append(xy)
            offset += step
        offset -= length
    return dots


def disc(radius, color):
    return f'''Shape {{ castShadows FALSE
        appearance PBRAppearance {{ baseColor 0 0 0 emissiveColor {color} metalness 0 }}
        geometry Cylinder {{ radius {radius} height .002 subdivision 24 }} }}'''


class NavigationOverlay:
    def __init__(self, world, index, color, sensors):
        self.path = []
        self.z = .032 + .004*index
        tag = f'COURSE_NAV_{index}'
        dark = '.025 .045 .065'
        ring = ''.join(
            f'Pose {{ translation 0 0 {k*.004} children [ {disc(radius, c)} ] }}'
            for k, (radius, c) in enumerate(((.129, dark), (.116, color),
                                            (.074, dark), (.044, color))))
        dots = ''.join(
            f'Pose {{ translation 0 0 -3 children [ {disc(.025, color)} ] }}'
            for _ in range(COUNT))
        world.getRoot().getField('children').importMFNodeFromString(-1, f'''
            DEF {tag} Transform {{ children [
                Pose {{ translation 0 0 -3 children [ {ring} ] }}
                {dots}
            ] }}''')
        group = world.getFromDef(tag)
        for sensor in sensors:
            if sensor:
                group.setVisibility(sensor, False)
        children = group.getField('children')
        self.fields = [children.getMFNode(i).getField('translation') for i in range(COUNT+1)]
        self.previous = []

    def receive(self, msg):
        if msg.header.frame_id == 'map':
            self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def update(self, position, target):
        markers = []
        if target:
            markers.append([*target, self.z+.014])
            markers.extend([*xy, self.z] for xy in route_dots(position, target, self.path))
        for i, xyz in enumerate(markers):
            if i >= len(self.previous) or math.dist(self.previous[i], xyz) > .001:
                self.fields[i].setSFVec3f(xyz)
            else:
                markers[i] = self.previous[i]
        for i in range(len(markers), len(self.previous)):
            self.fields[i].setSFVec3f(HIDDEN)
        self.previous = markers
