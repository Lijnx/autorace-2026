"""Independent Gazebo evaluation. Never import this module into a controller."""
import argparse
from pathlib import Path
import re

import numpy as np

from clearance import pixels, poses, tape_distances


def rectangle_gap(x, y, yaw, cx, cy, half_x, half_y):
    """Separating-axis lower bound for two rectangles, in millimetres."""
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = x-.0735*c-cx, y-.0735*s-cy
    gaps = np.maximum.reduce([
        abs(dx)-half_x-.1395*abs(c)-.11025*abs(s),
        abs(dy)-half_y-.1395*abs(s)-.11025*abs(c),
        abs(c*dx+s*dy)-.1395-half_x*abs(c)-half_y*abs(s),
        abs(-s*dx+c*dy)-.11025-half_y*abs(c)-half_x*abs(s),
    ])
    return round(1000*float(gaps.min()), 1)


def block_gaps(x, y, yaw, first):
    for index in range(3):
        cx = -.19 - index*.49
        cy = 1.72 - .188*(-1)**index*(1 if first == 'left' else -1)
        yield rectangle_gap(x, y, yaw, cx, cy, .0425, .09)


def check_parking(t, x, y, yaw, transitions, occupied):
    """Measure all corners in the free cell, independent of the reported choice."""
    names = ('park_select', 'park_enter', 'park_hold', 'park_reverse', 'park_return', 'to_gate')
    if not all(name in transitions for name in names) or np.any(
            np.diff([transitions[name] for name in names]) <= 0):
        raise ValueError('Missing or unordered parking stages')
    if t[0] > transitions['park_select'] or t[-1] < transitions['to_gate']:
        raise ValueError('Recording does not cover the parking manoeuvre')
    idx = np.flatnonzero((t >= transitions['park_hold']+.20) & (t <= transitions['park_reverse']-.05))
    if len(idx) < 2 or np.max(np.diff(t[idx])) > .10:
        raise ValueError('Missing parked samples')
    duration = t[idx[-1]]-t[idx[0]]
    drift = np.max(np.hypot(x[idx]-x[idx[0]], y[idx]-y[idx[0]]))
    # Inner edges of the white borders (Eugen2255/autorace-team, score_parking.py).
    lo, hi = (-.94, -.41) if occupied == 'left' else (-1.49, -.96)
    c, s = np.cos(yaw[idx]), np.sin(yaw[idx])
    margins = []
    for dx in (-.213, .066):
        for dy in (-.11025, .11025):
            u, v = x[idx]+dx*c-dy*s, y[idx]+dx*s+dy*c
            margins.extend([u-lo, hi-u, v-.48, 1.17-v])
    margin = float(np.min(margins))
    exit_idx = np.searchsorted(t, transitions['to_gate'])
    marker = rectangle_gap(x, y, yaw, -1.22 if occupied == 'left' else -.68, .87, .06, .09)
    divider = rectangle_gap(x, y, yaw, -.95, .825, .01, .345)
    angle = np.max(abs(yaw[idx]-np.pi/2))
    print(f'free bay: {"right" if occupied == "left" else "left"}, margin {margin*1000:.1f} mm, '
          f'held {duration:.3f} s, drift {drift*1000:.1f} mm, exit y={y[exit_idx]:.3f} m')
    print(f'marker gap {marker} mm, divider gap {divider} mm, heading error {np.degrees(angle):.2f}°')
    if (duration < 2. or drift > .005 or np.ptp(np.unwrap(yaw[idx])) > .015 or margin <= 0
            or min(marker, divider) <= 0 or angle > .15
            or abs(y[exit_idx]-.035) > .12 or abs(yaw[exit_idx]) > .20):
        raise ValueError('Parking check failed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('poses', type=Path)
    parser.add_argument('log', type=Path)
    parser.add_argument('first', choices=['left', 'right'])
    parser.add_argument('--occupied', choices=['left', 'right'])
    args = parser.parse_args()
    with args.poses.open() as stream:
        t, x, y, yaw = np.asarray(list(poses(stream))).T
    states = re.findall(r'\[lane_follower\]: (\w+) s=[\d.]+ t=([\d.]+)', args.log.read_text())
    if not states:
        raise ValueError('No mission transitions')
    print(' → '.join(name for name, _ in states))
    transitions = {name: float(stamp) for name, stamp in states}
    print('max sample gap (s):', round(float(np.max(np.diff(t))), 3))
    print('block gaps (mm):', *block_gaps(x, y, yaw, args.first))
    if args.occupied:
        check_parking(t, x, y, yaw, transitions, args.occupied)
    field = tape_distances()
    c, s = np.cos(yaw), np.sin(yaw)
    for group, offsets in [('wheels', [(0, .1079), (0, -.1079), (-.168, 0)]),
                           ('corners', [(a, b) for a in (-.213, .066) for b in (-.11025, .11025)])]:
        nearest = np.inf
        for dx, dy in offsets:
            u, v = pixels(x + dx*c - dy*s, y + dx*s + dy*c)
            if not ((u >= 0) & (v >= 0) & (u < field.shape[1]) & (v < field.shape[0])).all():
                raise ValueError('Outside the board')
            nearest = min(nearest, field[v, u].min())
        print(group, 'to tape (mm):', round(float(nearest), 1))
    for hold, resume in [('brake_hold', 'track'), ('gate_wait', 'gate_cross'), ('done', None)]:
        if hold not in transitions:
            continue
        # Exclude coast and allow a 50 ms timing margin before release.
        idx = np.flatnonzero((t >= transitions[hold]+.20) & (t <= transitions.get(resume, t[-1])-.05))
        if not len(idx):
            raise ValueError('Insufficient stop samples')
        i = idx[0]
        drift = np.max(np.hypot(x[idx]-x[i], y[idx]-y[i]))
        print(hold, 'xy (m):', round(float(x[i]), 4), round(float(y[i]), 4),
              'duration (s):', round(float(t[idx[-1]]-t[i]), 3),
              'max drift (mm):', round(1000*float(drift), 3))
        if hold == 'gate_wait':
            print('front to near edge (mm):', round(float((x[i]+.066*c[i]-.11025*abs(s[i])+.621)*1000), 1))
    # Far edge of the checkerboard, eastbound after the second hairpin.
    crossed = []
    if 'finish' in transitions and 'accelerate' in transitions:
        crossed = np.flatnonzero((t > transitions['finish']) & (x >= -1.386) & (y < -1.4) & (c > 0))
        if len(crossed):
            print('accelerate to crossing (s):', round(float(t[crossed[0]]-transitions['accelerate']), 3))
            print('axle past finish (mm):', round(float((x[-1]+1.386)*1000), 1))
    if not ('done' in transitions and states[-1][0] in ('done', 'shutdown') and len(crossed)):
        raise SystemExit('Incomplete lap')


if __name__ == '__main__':
    main()
