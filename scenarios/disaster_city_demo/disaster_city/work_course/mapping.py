"""Fused, map-frame LaserScan observations and reachable inspection goals."""
import math

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, label

from disaster_city.grid import CityGrid


class CourseMap(CityGrid):
    def __init__(self, path):
        super().__init__(path)
        self.pixels = np.array(self.image)
        self.prior = self.pixels.copy()
        y, x = np.indices(self.pixels.shape)
        self.x = self.origin[0] + (x + .5) * self.resolution
        self.y = self.top - (y + .5) * self.resolution
        self.visited = np.zeros(self.pixels.shape, bool)
        self.inspected = np.zeros(self.pixels.shape, bool)

    def scan(self, pose, ranges, angle_min, increment, minimum, maximum):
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

    def sites(self, robots, avoid):
        free = np.asarray(self.free)>240
        components, _ = label(free)
        anchors = [self.anchor(r['xy'])[0] for r in robots if r['ready']]
        connected = {components[y,x] for x,y in filter(None,anchors)}
        connected.discard(0)
        if not connected:
            return []
        # A reachable stand-off from an unknown boundary, or observed floor
        # which nobody has inspected closely enough to detect an incident.
        unknown_distance = distance_transform_edt(self.pixels!=205)*self.resolution
        candidates = []
        for row,col in zip(*np.where(np.isin(components,list(connected)))):
            p = self.center((col,row))
            iy,ix = int((self.top-p[1])/self.resolution),int((p[0]-self.origin[0])/self.resolution)
            if self.visited[iy,ix] or any(math.dist(p,q)<.55 for q in avoid):
                continue
            travel = min(math.dist(p,r['xy']) for r in robots)
            candidates.append((travel + float(self.inspected[iy,ix]) + min(unknown_distance[iy,ix],1.)*.2, p))
        goals = []
        for _,p in sorted(candidates):
            if all(math.dist(p,q)>.8 for q in goals):
                goals.append(list(p))
                if len(goals)==5:
                    break
        return goals
