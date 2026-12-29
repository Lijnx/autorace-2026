"""Local odometry and lane recovery (autorace-team 97c1b6d, section_sensors,
lane_axis, lane_map and lap_node). Only use centres measured on this leg.
"""
from collections import deque
import math

import cv2
import numpy as np

from lidar_perception.roadworks import absolute, relative


def jumped(delta, raw, dt):
    x, y, yaw = delta
    step = math.hypot(x, y)
    if max(map(abs, raw)) < 1e-9:
        return max(step, abs(yaw)) > 1e-9
    drive, link = min(dt, .30), min(dt, 3.5)
    return (step > max(.60*drive, min(.30*link, .50)) + .02
            or abs(yaw) > max(1.5*drive, min(.80*link, 1.)) + .10)


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class EdgeHistory:
    """Track inner edges separately, spacing observations by travel like LaneMap."""

    def __init__(self):
        self.samples = {color: deque(maxlen=32) for color in ('yellow', 'white')}

    def clear(self):
        for samples in self.samples.values():
            samples.clear()

    def retry_yellow(self, travel, lane, detector, p):
        """Retry the gate bend without a divider or glare beside tracked yellow."""
        yellow = self.samples['yellow']
        if (lane.error is not None or len(yellow) < 3 or travel-yellow[-3][0] > p['edge_memory_m']
                or not lane.yellow.any() or not lane.white.any()):
            return
        visible = lane.yellow.any(axis=1)
        edge = lane.yellow.shape[1]-1-lane.yellow[:, ::-1].argmax(axis=1)
        count, labels = cv2.connectedComponents(lane.white)
        reject = np.zeros(count, dtype=bool)
        for index in range(1, count):
            part = labels == index
            shared = visible & part.any(axis=1)
            if shared.sum() >= p['pair_overlap_m']*detector.SCALE:
                right = part.shape[1]-1-part[shared, ::-1].argmax(axis=1)
                reject[index] = np.all(right < edge[shared])
                # Once the real white edge leaves memory, a single reflection
                # can survive. Keep it if even one row could span the lane.
                if count == 2 and p.get('paired_lane_width_m'):
                    gap = part[shared].argmax(axis=1) - edge[shared]
                    reject[index] |= np.all(gap < p['paired_lane_width_m'][0]*detector.SCALE)
        if reject.any():
            lane.white = np.where(reject[labels], 0, lane.white)
            detector.select_target(lane)

    def observe(self, travel, pose, lane, detector, p, *, gate_bend=False):
        u, v = detector.origin
        scale = detector.SCALE
        rot = rotation(pose[2])
        changed = False
        pending = []
        for color, samples in self.samples.items():
            while samples and travel-samples[0][0] > p['edge_memory_m']:
                samples.popleft()
            mask = getattr(lane, color)
            if not mask.any():
                continue
            count, labels = cv2.connectedComponents(mask)
            previous = [points for s, points in samples if travel-s >= p['edge_baseline_m']]
            distances = None
            if previous:
                # Project the saved tape into this view. One distance transform
                # bounds the cost independently of the number of reflections.
                x, y = ((np.vstack(previous)-pose[:2]) @ rot).T
                cols = np.rint(u-y*scale).astype(int)
                rows = np.rint(v-x*scale).astype(int)
                valid = ((rows >= 0) & (rows < mask.shape[0])
                         & (cols >= 0) & (cols < mask.shape[1]))
                if valid.any():
                    field = np.ones_like(mask)
                    field[rows[valid], cols[valid]] = 0
                    distances = cv2.distanceTransform(field, cv2.DIST_L2, 5)
            candidates = []
            if count > 2 and distances is None:
                continue
            for index in range(1, count):
                part = labels == index
                rows = np.flatnonzero(part.any(axis=1))
                cols = (mask.shape[1]-1-part[rows, ::-1].argmax(axis=1)
                        if color == 'yellow' else part[rows].argmax(axis=1))
                if distances is not None:
                    offsets = distances[rows, cols]
                    tolerance = p['edge_tolerance_m']*scale
                    if np.median(offsets) > tolerance:
                        if not gate_bend or color != 'yellow':
                            continue
                        # On the gate bend the newly visible far end can be
                        # longer than the mapped tape. Require a continuous
                        # match at lookahead (autorace-team follow_visible_tape).
                        supported = np.zeros(len(mask), dtype=bool)
                        supported[rows] = offsets <= tolerance
                        changes = np.flatnonzero(np.diff(supported, prepend=False, append=False))
                        target = v-round(p['lookahead_m']*scale)
                        if not any(a <= target < b and b-a >= p['min_tape_m']*scale
                                   for a, b in changes.reshape(-1, 2)):
                            continue
                points = np.column_stack((v-rows, u-cols))/scale
                candidates.append((index, points @ rot.T + pose[:2]))
            if len(candidates) < count-1:
                # Preserve all consistent fragments, even on a dashed line.
                keep = np.zeros(count, dtype=bool)
                for index, _ in candidates:
                    keep[index] = True
                setattr(lane, color, np.where(keep[labels], mask, 0))
                changed = True
            if len(candidates) != 1:
                continue
            _, points = candidates[0]
            if not samples or travel-samples[-1][0] >= p['edge_spacing_m']:
                pending.append((color, points))
        if changed:
            detector.select_target(lane)
        self.retry_yellow(travel, lane, detector, p)
        if lane.error is not None:
            for color, points in pending:
                if getattr(lane, color).any():
                    self.samples[color].append((travel, points))


class LaneHistory:
    """Local map of paired tapes, transformed back to the current axle by odometry."""

    def __init__(self):
        self.frames = deque(maxlen=6)
        self.active = False

    def clear(self):
        self.frames.clear()
        self.active = False

    def observe(self, stamp, pose, lane, detector, p):
        self.active = False
        scale = detector.SCALE
        u, v = detector.origin
        rows = np.flatnonzero(lane.yellow.any(axis=1) & lane.white.any(axis=1))[::3]
        left = lane.yellow.shape[1]-1-lane.yellow[rows, ::-1].argmax(axis=1)
        right = lane.white[rows].argmax(axis=1)
        good = np.abs((right-left)/scale-2*p['half_lane_m']) < .08
        centres = [absolute(((v-row)/scale, (u-(a+b)/2)/scale, 0.), pose)
                   for row, a, b in zip(rows[good], left[good], right[good])]
        if len(centres) >= 8:
            self.frames.append((stamp, centres))
        else:
            self.clear()

    def target(self, pose, now, p):
        # A local least-squares axis replaces the team's global track drawing.
        # Interpolate only inside a measured stretch common to several frames.
        frames = [points for t, points in self.frames if 0 <= now-t <= 4.]
        if len(frames) < 3 or now-self.frames[-1][0] > 4.:
            return
        look = p['lookahead_m']
        samples = []
        for points in frames:
            xy = np.array([relative(point, pose)[:2] for point in points])
            xy = xy[abs(xy[:, 0]-look) < .20]
            if len(xy) >= 7 and xy[:, 0].min() <= look and xy[:, 0].max() >= look+.05:
                samples.extend(xy)
            else:
                return
        x, y = np.asarray(samples).T
        slope, error = np.polyfit(x-look, y, 1)
        residual = y-error-slope*(x-look)
        if abs(slope) < .6 and abs(error) < .12 and np.max(abs(residual)) < .035:
            return float(error)
