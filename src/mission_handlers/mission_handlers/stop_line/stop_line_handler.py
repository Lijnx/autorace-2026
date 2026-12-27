"""Measure the near edge of a transverse band in the projected lane."""
import cv2
import numpy as np


def line_distance(road, origin, scale):
    centre, far = origin
    width = round(.11 * scale)
    hsv = cv2.cvtColor(road[:, centre-width:centre+width], cv2.COLOR_BGR2HSV)
    white = cv2.inRange(hsv, (0, 0, 165), (179, 75, 255))
    rows = np.flatnonzero(white.mean(axis=1) > 190)
    for band in reversed(np.split(rows, np.flatnonzero(np.diff(rows) > 1)+1)):
        if .018*scale <= len(band) <= .065*scale:
            return float((far-band[-1])/scale)
    return None
