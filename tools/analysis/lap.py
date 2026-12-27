"""Independent Gazebo evaluation. Never import this module into a controller."""
import argparse
from pathlib import Path
import re

import numpy as np

from clearance import pixels, poses, tape_distances


def block_gaps(x, y, yaw, first):
    """Separating-axis lower bound for two rectangles, in millimetres."""
    c, s = np.cos(yaw), np.sin(yaw)
    for index in range(3):
        cx = -.19 - index*.49
        cy = 1.72 - .188*(-1)**index*(1 if first == 'left' else -1)
        dx, dy = x-.0735*c-cx, y-.0735*s-cy
        gaps = np.maximum.reduce([
            abs(dx)-.0425-.1395*abs(c)-.11025*abs(s),
            abs(dy)-.09-.1395*abs(s)-.11025*abs(c),
            abs(c*dx+s*dy)-.1395-.0425*abs(c)-.09*abs(s),
            abs(-s*dx+c*dy)-.11025-.09*abs(c)-.0425*abs(s),
        ])
        yield round(1000*float(gaps.min()), 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('poses', type=Path)
    parser.add_argument('log', type=Path)
    parser.add_argument('first', choices=['left', 'right'])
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
