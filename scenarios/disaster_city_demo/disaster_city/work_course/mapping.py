"""Fused, map-frame LaserScan observations and reachable inspection goals."""
import math

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, label

from disaster_city.grid import CityGrid
from .profile import room_mask


class CourseMap(CityGrid):
    def __init__(self, path):
        super().__init__(path)
        self.pixels = np.array(self.image)
        self.room = room_mask(self.image.size)
        self.prior = self.pixels.copy()
        y, x = np.indices(self.pixels.shape)
        self.x = self.origin[0] + (x + .5) * self.resolution
        self.y = self.top - (y + .5) * self.resolution
        self.visited = np.zeros(self.pixels.shape, bool)
        self.inspected = np.zeros(self.pixels.shape, bool)
        self.scan_coverage = np.zeros(self.pixels.shape, dtype=np.uint8)

    def scan(self, pose, ranges, angle_min, increment, minimum, maximum, *, peer_xy=None, robot_id=None, peers=()):
        if len(ranges)==0 or increment <= 0 or maximum <= minimum:
            return
        x, y, yaw = pose
        dx, dy = self.x-x, self.y-y
        distance = np.hypot(dx, dy)
        angle = (np.arctan2(dy, dx)-yaw-angle_min+increment/2) % math.tau
        beam = np.floor(angle/increment).astype(int)
        length = np.asarray(ranges)[np.minimum(beam, len(ranges)-1)]
        valid = (beam < len(ranges)) & (length >= minimum) & ~np.isnan(length)
        limit = np.minimum(length, min(2.0, maximum))
        free = valid & (distance < limit-self.resolution*.65)
        hit = valid & (length < min(2.0, maximum)) & (abs(distance-length) <= self.resolution*.65)
        for peer in peers if peer_xy is None else [peer_xy, *peers]:
            # Exclude returns from the other LIMO from the persistent map only.
            # Keep the measured range limit: nothing behind a peer becomes free.
            # Footprint half-diagonal ~0.20 m plus one cell of pose/scan margin.
            px,py=peer
            hit &= (self.x-px)**2 + (self.y-py)**2 > .25**2
        if robot_id is not None:
            self.scan_coverage[free] |= 1 << robot_id
        self.visited |= distance < .23
        self.inspected |= free & (distance <= .95)
        mutable = self.prior == 205
        before = self.pixels.copy()
        self.pixels[free & mutable] = 254
        self.pixels[hit & mutable] = 0
        if not np.array_equal(before, self.pixels):
            self.image = Image.fromarray(self.pixels.copy())
            clearance = distance_transform_edt(self.pixels > 240)*self.resolution
            inflated = Image.fromarray(np.uint8(clearance > .16)*254)
            self.free = inflated.resize((self.width,self.height),getattr(Image,'Resampling',Image).NEAREST)
            self.cache.clear()

    def visible(self, a, b):
        for u in np.linspace(0,1,max(2,math.ceil(math.dist(a,b)/self.resolution)+1)):
            col = math.floor((a[0]+(b[0]-a[0])*u-self.origin[0])/self.resolution)
            row = math.floor((self.top-a[1]-(b[1]-a[1])*u)/self.resolution)
            if not (0 <= col < self.image.width and 0 <= row < self.image.height and self.pixels[row,col]>240):
                return False
        return True

    def scanned_by(self, xy, robot_id):
        col,row = self.cell(xy)
        return self.pixels[row,col]>240 and bool(self.scan_coverage[row,col] & (1 << robot_id))

    def unknown_view(self, cells, headings):
        """Count directions likely to reveal an unknown area within 1 m."""
        angles = headings[:, None] + np.deg2rad(np.arange(-105, 106, 15))
        steps = np.arange(1, math.floor(1./self.resolution)+1)
        dx = np.rint(np.cos(angles[:, :, None])*steps).astype(int)
        dy = np.rint(np.sin(angles[:, :, None])*steps).astype(int)
        cols = cells[:, 1, None, None]+dx
        rows = cells[:, 0, None, None]-dy
        height, width = self.pixels.shape
        inside = (rows>=0) & (rows<height) & (cols>=0) & (cols<width)
        rows = rows.clip(0, height-1)
        cols = cols.clip(0, width-1)
        values = self.pixels[rows, cols]
        clear = np.logical_and.accumulate(inside & (values>200) & ~self.room[rows, cols], axis=-1)
        # Require several cells in a direction so a thin strip of scan noise
        # at a wall does not attract a fresh navigation goal.
        return np.count_nonzero(np.count_nonzero(clear & (values==205), axis=-1)>=4, axis=-1)

    def sites(self, robots, avoid, *, robot_id=None, side=None, minimum_y=None,
              share_territory=False, recheck=False):
        free = np.asarray(self.free)>240
        components, _ = label(free)
        idle = [r for r in robots if r['ready'] and r['role']=='idle'
                and (robot_id is None or r.get('id')==robot_id)]
        busy = [r for r in robots if r['ready'] and r['role']!='idle']
        anchors = [self.anchor(r['xy'])[0] for r in idle]
        connected = {components[y,x] for x,y in filter(None,anchors)}
        connected.discard(0)
        if not connected:
            return []
        # Goals must lie on known, connected floor. Their value comes from
        # the unknown area a sensor could see from that floor.
        clearance = distance_transform_edt(self.pixels>240)*self.resolution
        cells = []
        headings = []
        survey = []
        candidates = []
        forward = []
        open_floor = []
        second_views = []
        for row,col in zip(*np.where(np.isin(components,list(connected)))):
            p = self.center((col,row))
            if minimum_y is not None and p[1] < minimum_y:
                continue
            if side is not None:
                split_x,left = side
                if (p[0]<split_x)!=left:
                    continue
            iy,ix = int((self.top-p[1])/self.resolution),int((p[0]-self.origin[0])/self.resolution)
            if self.room[iy,ix] or self.visited[iy,ix] or any(math.dist(p,q)<.55 for q in avoid):
                continue
            # A busy peer cannot take a new goal. Keep its side of the search
            # area reserved instead of sending the idle LIMO across its path.
            robot = min(idle, key=lambda r:math.dist(p,r['xy']))
            x,y = robot['xy']
            travel = math.dist(p,robot['xy'])
            peer_distance = .8 if share_territory else max(.8,travel)
            if any(math.dist(p,r['xy'])<peer_distance or
                   (r['target'] and math.dist(p,r['target'])<.8) for r in busy):
                continue
            bearing = math.atan2(p[1]-y,p[0]-x)
            turn = abs(math.remainder(bearing-robot.get('yaw',bearing),math.tau))
            cells.append((iy,ix))
            headings.append(bearing)
            survey.append((travel+.4*turn, p, travel>=.7 and clearance[iy,ix]>=.32))
            if self.inspected[iy,ix]:
                # A scan from a passing peer need not cover this camera viewpoint.
                # Only revisit mapped floor the fleet has never driven over.
                if recheck and .65 <= travel <= 2.2 and clearance[iy,ix] >= .30:
                    seen = bool(self.scan_coverage[iy,ix] & (1 << robot['id']))
                    second_views.append((travel + .4*turn + .6*seen, p))
                continue
            # No useful view of unknown cells may remain while mapped floor
            # still needs a close inspection for people.
            candidates.append((travel,p))
            if len(robots)<2 or travel<.7 or clearance[iy,ix]<.32:
                continue
            open_floor.append((travel+.4*turn,p))
            if turn<=math.radians(50) and travel<=1.8:
                forward.append((travel+.6*turn,p))
        if not cells:
            return []
        gain = self.unknown_view(np.asarray(cells), np.asarray(headings))
        frontier = [(cost-.12*score,p,open_approach)
                    for (cost,p,open_approach),score in zip(survey,gain) if score>=3]
        preferred = [(cost,p) for cost,p,open_approach in frontier if open_approach]
        options = preferred or [(cost,p) for cost,p,_ in frontier] or forward or open_floor or candidates
        goals = []
        # Keep ordinary exploration first. Only add nearby, visible second
        # viewpoints so that extra inspections do not send robots around walls.
        limit = 12 if share_territory else 5
        for choices in (options, second_views):
            for _,p in sorted(choices):
                if any(math.dist(p,q)<=.8 for q in goals):
                    continue
                if choices is second_views and not self.visible(idle[0]['xy'], p):
                    continue
                goals.append(list(p))
                if len(goals) == limit:
                    return goals
        return goals
