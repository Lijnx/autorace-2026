"""Offline only: Gazebo pose JSONL -> wheel and corner clearances in millimetres."""
import csv
import json
from pathlib import Path
import sys

import cv2
import numpy as np


MESHES = Path(__file__).resolve().parents[2] / 'src/simulation/robot_bringup/worlds/autorace_2026/meshes'


def pixels(x, y):
    # 5.20 x 4.70 m board, 1 mm raster, world origin in the centre.
    return np.rint(2600 + 1000 * x).astype(int), np.rint(2350 - 1000 * y).astype(int)


def tape_distances():
    tape = np.zeros((4700, 5200), np.uint8)
    for surface in ('surface-02.stl', 'surface-03.stl'):
        mask = np.zeros_like(tape)
        # Binary STL: 80-byte header, triangle count, normal/vertices/attribute.
        triangles = np.fromfile(MESHES / surface, dtype='<3f4,(3,3)<f4,<u2', offset=84)
        for points in triangles['f1']:
            uv = np.column_stack(pixels(points[:, 0], points[:, 1]))
            cv2.fillConvexPoly(mask, uv.astype(np.int32), 1)
        # Ignore disconnected stop line, braking stripes, finish pattern, etc.
        _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        largest = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
        tape[labels == largest] = 1
    return cv2.distanceTransform(1 - tape, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)


def poses(lines):
    for line in lines:
        message = json.loads(line)
        for pose in message.get('pose', []):
            if pose.get('name') != 'robocar':
                continue
            stamp = message['header']['stamp']
            time = int(stamp.get('sec', 0)) + stamp.get('nsec', 0) * 1e-9
            p = pose.get('position', {})
            x, y, z, w = (pose['orientation'].get(k, 0.) for k in 'xyzw')
            yaw = np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
            yield time, p.get('x', 0.), p.get('y', 0.), yaw


def main():
    field = tape_distances()
    wheels = [(0., .1079), (0., -.1079), (-.168, 0.)]
    corners = [(a, b) for a in (-.213, .066) for b in (-.11025, .11025)]
    output = csv.writer(sys.stdout)
    output.writerow(['stamp', 'x', 'y', 'yaw', 'wheel_mm', 'corner_mm'])
    for stamp, x, y, yaw in poses(sys.stdin):
        c, s = np.cos(yaw), np.sin(yaw)

        def distance(points):
            nearest = np.inf
            for dx, dy in points:
                u, v = pixels(x + dx*c - dy*s, y + dx*s + dy*c)
                if not (0 <= u < field.shape[1] and 0 <= v < field.shape[0]):
                    raise ValueError(f'Outside board at t={stamp}')
                nearest = min(nearest, field[v, u])
            return round(float(nearest), 1)

        output.writerow([round(stamp, 6), x, y, yaw, distance(wheels), distance(corners)])


if __name__ == '__main__':
    main()
