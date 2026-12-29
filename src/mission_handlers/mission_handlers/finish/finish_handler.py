"""Checkerboard in the same calibrated floor projection as the lane."""
import cv2
import numpy as np


def finish_distance(road, origin, scale):
    """Alternating squares in two adjacent rows, relative to the drive axle."""
    hsv = cv2.cvtColor(road, cv2.COLOR_BGR2HSV)
    white = cv2.inRange(hsv, (0, 0, 180), (179, 80, 255)) > 0
    centre, far = origin
    roi = white[:, centre-48:centre+48]
    transitions = (roi[:, 1:] != roi[:, :-1]).sum(axis=1)
    rows = np.flatnonzero(transitions >= 6)
    for row in rows:
        for step in (6, 8, 10):
            if row+step < len(roi) and transitions[row+step] >= 6:
                if np.mean(roi[row] != roi[row+step]) > .64:
                    return float((far-row-step)/scale)
    return None
