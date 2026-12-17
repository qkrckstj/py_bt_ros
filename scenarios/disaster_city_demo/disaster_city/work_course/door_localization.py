"""Find an initial stationary LIMO pose using the existing doorway map."""

import math

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, map_coordinates


def laser_pose(base, mount):
    x, y, yaw = base
    mx, my, angle = mount
    return (x + mx * math.cos(yaw) - my * math.sin(yaw),
            y + mx * math.sin(yaw) + my * math.cos(yaw), yaw + angle)


class DoorLocalization:
    def __init__(self, path, origin, resolution, starts, yaw):
        image = np.asarray(Image.open(path).convert('L'))
        self.resolution = resolution
        self.origin_x = origin[0]
        self.top = origin[1] + image.shape[0] * resolution
        self.occupied = (image < 100).astype(float)
        self.wall_distance = distance_transform_edt(self.occupied == 0) * resolution
        # Search the approach connecting both start pads and the doorway.
        x, y = np.asarray(starts).T
        step = .035
        xx, yy = np.meshgrid(np.arange(min(x) - .45, max(x) + .35, step),
                             np.arange(min(y) - .55, max(y) + .35, step))
        free = self.sample(image.astype(float), xx, yy, 0) > 240
        self.x, self.y = xx[free, None], yy[free, None]
        self.yaws = yaw + np.deg2rad(np.arange(-60, 61, 3))

    def sample(self, image, x, y, outside):
        row = (self.top - y) / self.resolution - .5
        col = (x - self.origin_x) / self.resolution - .5
        return map_coordinates(image, [row, col], order=1, mode='constant', cval=outside)

    def fit(self, ranges, angles, mount):
        beams = np.flatnonzero(np.isfinite(ranges) & (ranges >= .15) & (ranges <= 2.0))[::2]
        if len(beams) < 25 or np.ptp(angles[beams]) < math.pi / 2:
            return None
        distances, bearings = ranges[beams], angles[beams]
        scores, inliers = [], []
        for yaw in self.yaws:
            x, y, heading = laser_pose((self.x, self.y, yaw), mount)
            dx, dy = np.cos(bearings + heading) * distances, np.sin(bearings + heading) * distances
            error = self.sample(self.wall_distance, x + dx, y + dy, .25)
            blocked = sum(self.sample(self.occupied, x + dx * f, y + dy * f, 0)
                          for f in (.35, .6, .8, .9))
            scores.append(np.minimum(error, .25).mean(axis=1) + .06 * blocked.mean(axis=1))
            inliers.append((error <= .10).mean(axis=1))
        return self.select_pose(np.asarray(scores), np.asarray(inliers))

    def select_pose(self, scores, inliers):
        position_radius = .22
        heading_radius = math.radians(18)
        score_window = .012
        yi, pi = np.unravel_index(scores.argmin(), scores.shape)
        best_score = scores[yi, pi]
        near_xy = np.hypot(self.x[:, 0] - self.x[pi, 0], self.y[:, 0] - self.y[pi, 0]) <= position_radius
        near_heading = np.abs(self.yaws - self.yaws[yi]) <= heading_radius
        nearby = near_heading[:, None] & near_xy[None, :]
        alternatives = scores[~nearby]
        margin = float(alternatives.min() - best_score) if alternatives.size else 0.
        headings, positions = np.nonzero(nearby & (scores - best_score <= score_window))
        poses = np.column_stack((self.x[positions, 0], self.y[positions, 0], self.yaws[headings]))
        weights = np.exp(-(scores[headings, positions] - best_score) / (score_window / 2))
        center = np.average(poses, axis=0, weights=weights)
        # Keep the estimate on a free map cell even when the mean lies on a wall.
        scale = (position_radius, position_radius, heading_radius)
        representative = int(np.argmin(np.sum(((poses - center) / scale)**2, axis=1)))
        yj, pj = headings[representative], positions[representative]
        return (tuple(float(value) for value in poses[representative]),
                float(scores[yj, pj]), margin, float(inliers[yj, pj]), len(poses))

    def estimate(self, frames, angle_min, increment, mount):
        ranges = np.asarray(frames, dtype=float)
        ranges[~np.isfinite(ranges) | (ranges < .15)] = np.inf
        angles = angle_min + np.arange(ranges.shape[1]) * increment
        first = self.fit(np.median(ranges[:len(ranges) // 2], axis=0), angles, mount)
        second = self.fit(np.median(ranges[len(ranges) // 2:], axis=0), angles, mount)
        if first is None or second is None:
            return None, {'state': 'insufficient_scan'}
        a, b = first[0], second[0]
        margin = min(first[2], second[2])
        stable = math.dist(a[:2], b[:2]) <= .08 and abs(a[2] - b[2]) <= math.radians(8)
        good_match = max(first[1], second[1]) <= .08 and min(first[3], second[3]) >= .65
        accepted = stable and good_match and margin >= .012
        return (b if accepted else None), {
            'state': 'accepted' if accepted else 'ambiguous',
            'candidate_xy_yaw': [round(value, 3) for value in b],
            'score_margin': round(margin, 4),
            'nearby_candidates': second[4],
        }
