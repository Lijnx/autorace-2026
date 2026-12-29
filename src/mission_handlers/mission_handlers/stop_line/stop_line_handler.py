"""Measure the near edge of a transverse band in the projected lane."""
import cv2
import numpy as np


def line_distance(road, origin, scale, min_contrast=30):
    centre, far = origin
    width = round(.11 * scale)
    hsv = cv2.cvtColor(road[:, centre-width:centre+width], cv2.COLOR_BGR2HSV)
    white = cv2.inRange(hsv, (0, 0, 130), (179, 50, 255))
    rows = np.flatnonzero(white.mean(axis=1) > 190)
    value = hsv[:, :, 2]
    depth = round(.04 * scale)
    for band in reversed(np.split(rows, np.flatnonzero(np.diff(rows) > 1)+1)):
        if not .020*scale <= len(band) <= .065*scale:
            continue
        # A reflection can cross the white threshold without either edge
        # standing out from the pavement. Skip one pixel beside each edge.
        front, back = band[0]-1, band[-1]+2
        if front < depth or back+depth > len(value):
            continue
        floor = max(np.median(value[front-depth:front]), np.median(value[back:back+depth]))
        if np.median(value[band]) - floor >= min_contrast:
            return float((far-band[-1])/scale)
    return None
