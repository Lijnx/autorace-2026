"""Estimate height and pitch from two floor views; check scale on a third."""
import argparse
from pathlib import Path

import cv2 as cv
import numpy as np
import yaml

from calibrate_camera import GRID, SIZE, detect


def corners(path):
    image = cv.imread(str(path), cv.IMREAD_GRAYSCALE)
    if image is None or image.shape[::-1] != SIZE:
        raise ValueError(f'{path}: нужен кадр 640×480')
    points, _ = detect(image)
    if points is None:
        raise ValueError(f'{path}: сетка 9×6 не найдена')
    return points


def floor_pose(points, square_mm, k, d):
    grid = GRID * square_mm
    ok, r, t = cv.solvePnP(grid, points, k, d)
    if not ok:
        raise ValueError('Не удалось определить положение доски')
    rotation = cv.Rodrigues(r)[0]
    if np.min(grid @ rotation[2] + t[2, 0]) <= 0:
        raise ValueError('Мишень за камерой')
    # Optical frame: X right, Y down, Z forward. Orient normal towards the floor.
    n = rotation[:, 2] * np.sign(rotation[1, 2])
    height = n @ t[:, 0]
    pitch = np.arctan2(n[2], np.hypot(n[0], n[1]))
    roll = np.arctan2(n[0], n[1])
    residual = cv.projectPoints(grid, r, t, k, d)[0] - points
    rms = np.sqrt(np.mean(np.sum(residual**2, axis=2)))
    if not (height > 0 and rms <= 1 and abs(np.degrees(roll)) <= 1):
        raise ValueError(f'Проверить плоскость и крен: {height=} {rms=} roll_deg={np.degrees(roll)}')
    return height, pitch, roll, rms


def spans(points, k, d, height, pitch):
    # Inverse of LaneDetector's pitch-only projection. Translation cancels in spans.
    x, y = cv.undistortPoints(points, k, d).reshape(6, 9, 2).transpose(2, 0, 1)
    c, s = np.cos(pitch), np.sin(pitch)
    if not np.all(s + y * c > 0):
        raise ValueError('Часть мишени выше горизонта')
    z = height / (s + y * c)
    xy = np.stack(((c - y * s) * z, -x * z), axis=-1)
    return (np.linalg.norm(xy[:, 0] - xy[:, -1], axis=1),
            np.linalg.norm(xy[0] - xy[-1], axis=1))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('camera_info', type=Path)
    parser.add_argument('square_mm', type=float)
    parser.add_argument('views', type=Path, nargs=2)
    parser.add_argument('check', type=Path)
    args = parser.parse_args()
    if not 0 < args.square_mm < 1000 or len({p.resolve() for p in [*args.views, args.check]}) != 3:
        parser.error('Нужны размер клетки в мм и три разных положения листа')
    info = yaml.safe_load(args.camera_info.read_text())
    if (info['image_width'], info['image_height']) != SIZE or info['distortion_model'] != 'plumb_bob':
        parser.error('Нужна калибровка plumb_bob для 640×480')
    k = np.array(info['camera_matrix']['data'], float).reshape(3, 3)
    d = np.array(info['distortion_coefficients']['data'], float)
    cv.setNumThreads(3)
    poses = []
    for path in args.views:
        h, p, roll, rms = floor_pose(corners(path), args.square_mm, k, d)
        poses.append((h, p))
        print(f'{path}: h={h:.3f} mm, pitch={np.degrees(p):.3f}°, '
              f'roll={np.degrees(roll):.3f}°, RMS={rms:.3f} px')
    dh, dp = np.abs(np.subtract(*poses))
    if dh > 2 or np.degrees(dp) > .3:
        parser.error('Высота или наклон расходятся. Проверить крепление и плоскость листа.')
    h, p = np.mean(poses, axis=0)
    # Match the profile derived from the mean tilt rounded to 0.01 degree.
    h, p = round(h, 2), round(np.radians(round(np.degrees(p), 2)), 5)
    print(f'camera_xyz[2]={h / 1000:.5f} m, camera_pitch={p:.5f} rad')
    widths, lengths = spans(corners(args.check), k, d, h, p)
    for axis, values, count in [('width', widths, 8), ('length', lengths, 5)]:
        expected = args.square_mm * count
        print(f'{axis}: {np.median(values):.2f} mm (median), '
              f'{min(values):.2f}…{max(values):.2f} mm, expected {expected:g} mm')


if __name__ == '__main__':
    main()
