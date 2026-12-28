"""Passive start alignment, adapted from autorace-team 97c1b6d, stand.py/place.py.

Use the two observed tapes and the chequered strip in axle coordinates.
No world frame, simulator drawing or assumed fixed lens pitch.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class Placement:
    pitch: float
    yaw: float
    left: float
    ahead: float
    width: float

    def hint(self):
        for value, limit, unit, positive, negative in (
                (math.degrees(self.yaw), 6, '°', 'вправо', 'влево'),
                (100*self.left, 5, ' см', 'влево', 'вправо'),
                (100*self.ahead, 6, ' см', 'вперёд', 'назад')):
            if abs(value) > limit:
                return f'Поправьте на {abs(value):.0f}{unit} {positive if value > 0 else negative}.'
        return ''


def _line(mask, side, rays):
    """Fit u = a*v + b to the inner edge. Reject short runs and reflections."""
    starts = np.diff(np.pad(mask.astype(np.int8), ((0, 0), (1, 1))), axis=1)
    rows, lo = np.nonzero(starts == 1)
    _, hi = np.nonzero(starts == -1)
    u = hi-1 if side < 0 else lo
    valid = ((hi-lo >= 5) & (hi-lo <= 44) & (rows >= 180) & (rows < 365)
             & ((u-320)*side > 60))
    if valid.sum() < 30:
        return
    x, y = rays(u[valid], rows[valid])
    # Vote over the range of plausible tape slopes, then refit the inliers.
    slopes = side*np.arange(2.2, 4.81, .05)
    bins = np.rint((x-y*slopes[:, None])*30).astype(int)
    votes = np.array([np.bincount(np.clip(row+60, 0, 120), minlength=121) for row in bins])
    i, j = np.unravel_index(votes.argmax(), votes.shape)
    a, b = slopes[i], (j-60)/30
    for tol in (.036, .020, .014):
        keep = abs(x-a*y-b) < tol
        if keep.sum() < 28 or np.ptp(y[keep]) < .14:
            return
        a, b = np.polyfit(y[keep], x[keep], 1)
    return a, b


def placement(bgr, k, distortion, params):
    if bgr.shape != (480, 640, 3):
        return
    matrix = np.asarray(k, float).reshape(3, 3)

    def rays(u, v):
        pixels = np.column_stack((u, v)).astype(float)
        return cv2.undistortPoints(pixels, matrix, np.asarray(distortion, float)).reshape(-1, 2).T

    h, s, v = cv2.split(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV))
    yellow = (h >= 9) & (h <= 34) & (s >= 55) & (v >= 105)
    white = (s < 58) & (v >= 165)
    l, r = _line(yellow, -1, rays), _line(white, 1, rays)
    if l is None or r is None or not l[0] < 0 < r[0]:
        return
    horizon = (l[1]-r[1])/(r[0]-l[0])
    pitch = math.atan(-horizon)
    yaw = math.atan((l[0]*horizon+l[1])*math.cos(pitch))
    if not -.05 < pitch < .30 or abs(yaw) > .32:
        return
    x, y, z = params['camera_xyz']
    c, t = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)

    def lateral(line):
        a, b = line
        return (x-z*sp)*t + (y-z*(a*cp-b*sp))*c

    left, right = lateral(l), lateral(r)
    width = left-right
    if abs(width-2*params['half_lane_m']) > .085:
        return
    # Use the far edges of the two 4 cm rows: when parked too close the
    # bottom of the nearer row is clipped (first start on boot 129).
    mask = cv2.erode(white.astype('uint8'), np.ones((5, 5), np.uint8))
    stats = cv2.connectedComponentsWithStats(mask)[2][1:]
    squares = [(u+w/2, row-2) for u, row, w, d, area in stats
               if row > 235 and 22 < w < 160 and 5 < d < 85 and area > .5*w*d]
    if len(squares) < 5:
        return
    u, v = rays(*zip(*squares))
    depth = z/(sp+cp*v)
    forward = (x+depth*(cp-sp*v))*c - (y-depth*u)*t
    for near in sorted(forward):
        first = abs(forward-near) < .012
        second = abs(forward-near-.04) < .015
        if first.sum() >= 2 and second.sum() >= 2 and np.ptp(u[first]) > .35:
            distance = np.median(forward[first])-.04
            return Placement(pitch, yaw, (left+right)/2,
                             float(distance-params['start_behind_m']), width)
