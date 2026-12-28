"""Local odometry and lane recovery (autorace-team 97c1b6d, section_sensors,
lane_axis, lane_map and lap_node). Only use centres measured on this leg.
"""
from collections import deque
import math
from types import SimpleNamespace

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
        self.trace = deque(maxlen=64)
        self.missing = False
        self.detector = None

    def clear(self):
        for samples in self.samples.values():
            samples.clear()
        self.trace.clear()
        self.missing = False
        self.detector = None

    def observe(self, stamp, travel, pose, lane, detector, p):
        if self.detector is not detector:
            self.clear()
            self.detector = detector
        if not self.trace or travel-self.trace[-1][0] >= p['edge_spacing_m']:
            self.trace.append((travel, pose[:2]))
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
            previous = [points for s, _, points in samples if travel-s >= p['edge_baseline_m']]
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
                if distances is not None and np.median(distances[rows, cols]) > (
                        p['edge_tolerance_m']*scale):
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
                pending.append((samples, points))
        if changed:
            detector.select_target(lane)
        self.missing = not (lane.white.any() or lane.yellow.any())
        if lane.error is not None:
            for samples, points in pending:
                samples.append((travel, stamp, points))

    def target(self, pose, travel, now, p):
        """Require three independent views of the same stretch, without extrapolation."""
        if not self.missing or self.detector is None:
            return
        detector = self.detector
        rot = rotation(pose[2])
        errors = []
        for color, samples in self.samples.items():
            if len(samples) < 3 or travel-samples[-1][0] > p['edge_recovery_m']:
                continue
            estimates = []
            for _, stamp, points in list(samples)[-3:]:
                if not 0 <= now-stamp <= p['edge_recovery_age_s']:
                    break
                x, y = ((points-pose[:2]) @ rot).T
                uv = np.rint(detector.origin - np.column_stack((y, x))*detector.SCALE).astype(int)
                shape = detector.map.shape[:2]
                valid = ((uv >= 0) & (uv < shape[::-1])).all(axis=1)
                mask = np.zeros(shape, np.uint8)
                mask[uv[valid, 1], uv[valid, 0]] = 255
                empty = np.zeros_like(mask)
                view = SimpleNamespace(white=empty, yellow=empty)
                setattr(view, color, mask)
                detector.select_target(view)
                if view.target is None:
                    break
                # The closest point must be on the measured curve, not a tip
                # whose distance alone would create a spurious steering goal.
                idx = np.argmin(((uv-view.target)**2).sum(axis=1))
                if idx < 3 or idx+3 >= len(uv) or not valid[idx-3:idx+4].all():
                    break
                estimates.append(view.error)
            if len(estimates) == 3:
                errors.extend(estimates)
        if errors and np.ptp(errors) <= p['edge_tolerance_m']:
            return float(np.median(errors))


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
