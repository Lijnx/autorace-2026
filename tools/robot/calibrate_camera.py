"""Fit the 640x480 USB camera from a series of 9x6 inner-corner targets."""
import argparse
import json
from pathlib import Path

import cv2 as cv
import numpy as np
import yaml


SIZE = (640, 480)
PATTERN = (9, 6)
# A common scale suffices for intrinsics. No metric pose is exported.
GRID = np.zeros((54, 3), np.float32)
GRID[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2)


def detect(gray):
    flags = cv.CALIB_CB_EXHAUSTIVE | cv.CALIB_CB_ACCURACY | cv.CALIB_CB_NORMALIZE_IMAGE
    for scale in (1, 2, 3, 4):
        # Floor views are foreshortened. Restore original pixel centres before fitting.
        top = 0 if scale == 1 else 210
        image = cv.resize(gray[top:], None, fx=1, fy=scale, interpolation=cv.INTER_CUBIC)
        found, points = cv.findChessboardCornersSB(image, PATTERN, flags=flags)
        if found:
            points[:, :, 1] = (points[:, :, 1] + .5) / scale - .5 + top
            return points, scale
    return None, None


def fit(views):
    if len(views) < 15:
        raise ValueError('Мало пригодных кадров для калибровки')
    return cv.calibrateCameraExtended([GRID] * len(views), list(views.values()), SIZE, None, None)


def estimate(views):
    *_, errors = fit(views)
    initial = dict(zip(views, errors.ravel().tolist()))
    kept = {name: p for name, p in views.items() if initial[name] <= .85}
    rms, k, d, _, _, std, _, errors = fit(kept)
    if not np.isfinite(rms) or rms > .6 or not np.isfinite(d).all() or not np.isfinite(k).all():
        raise ValueError('Проверьте качество серии и размер мишени')
    # Cross-check intrinsics on held-out views. Only the board pose is fitted per view.
    validation = {}
    for i in range(5):
        test = list(kept)[i::5]
        _, matrix, dist, *_ = fit({n: p for n, p in kept.items() if n not in test})
        for name in test:
            ok, rv, tv = cv.solvePnP(GRID, kept[name], matrix, dist)
            if not ok:
                raise ValueError(f'Нет решения для {name}')
            projected, _ = cv.projectPoints(GRID, rv, tv, matrix, dist)
            diff = (projected - kept[name]).reshape(-1, 2)
            validation[name] = float(np.sqrt(np.mean(np.sum(diff**2, axis=1))))
    return k, d, dict(rms_px=rms, initial_px=initial, kept_px=dict(zip(kept, errors.ravel().tolist())),
                      validation_px=validation, std_intrinsics=std.ravel()[:9].tolist())


def camera_info(k, d):
    def matrix(a):
        return dict(rows=a.shape[0], cols=a.shape[1], data=a.ravel().tolist())

    return dict(image_width=SIZE[0], image_height=SIZE[1],
                camera_name='global_shutter_camera:_global_s',
                camera_matrix=matrix(k), distortion_model='plumb_bob',
                distortion_coefficients=matrix(d.reshape(1, 5)),
                rectification_matrix=matrix(np.eye(3)),
                projection_matrix=matrix(np.column_stack((k, np.zeros(3)))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('series', type=Path)
    parser.add_argument('output', type=Path, help='Новый каталог результатов')
    args = parser.parse_args()
    focus = int((args.series / 'focus.txt').read_text())
    if not 0 <= focus <= 1023:
        parser.error('Недопустимый фокус')
    cv.setNumThreads(3)
    views, scales = {}, {}
    for path in sorted(args.series.glob('*.png')):
        gray = cv.imread(str(path), cv.IMREAD_GRAYSCALE)
        if gray is None or gray.shape[::-1] != SIZE:
            parser.error(f'Ожидается кадр 640×480: {path}')
        points, scales[path.name] = detect(gray)
        if points is not None:
            views[path.name] = points
    k, d, report = estimate(views)
    report.update(focus=focus, scale=scales, opencv=cv.__version__)
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    (args.output / 'camera.local.yaml').write_text(yaml.safe_dump(camera_info(k, d), sort_keys=False))
    (args.output / 'focus.local.txt').write_text(f'{focus}\n')
    validation = np.array(list(report['validation_px'].values()))
    print(f"Кадров: {len(scales)}, сеток: {len(views)}, отобрано: {len(validation)}")
    print(f"RMS: {report['rms_px']:.3f} px, проверка 5 групп: "
          f"{np.sqrt(np.mean(validation**2)):.3f} px, максимум: {max(validation):.3f} px")
    print(k, d)


if __name__ == '__main__':
    main()
