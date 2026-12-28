"""Local odometry and lane recovery (autorace-team 97c1b6d, section_sensors,
lane_axis, lane_map and lap_node). Only use centres measured on this leg.
"""
from collections import deque
import math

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
