"""Fit the bay divider in the floor image and check both cells with C1."""
import math

import cv2
import numpy as np

from lidar_perception.roadworks import absolute, relative


def free_bay(lane, detector, points):
    """Return a local frame centred on the road opposite the free cell."""
    hsv = cv2.cvtColor(lane.road, cv2.COLOR_BGR2HSV)
    blue = cv2.inRange(hsv, (95, 92, 75), (132, 255, 255))
    white = cv2.inRange(hsv, (0, 0, 170), (179, 60, 255))
    centre, far = detector.origin
    scale = detector.SCALE
    if np.count_nonzero(blue[:, :centre]) < 500:
        return None
    for contour in cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        x, y, w, h = cv2.boundingRect(contour)
        if x+w > centre or w < 32 or h > .48*w or y < 5:
            continue
        # Blue on either side distinguishes the divider from the entry edge.
        around = cv2.dilate(cv2.drawContours(np.zeros_like(blue), [contour], 0, 255, -1),
                            np.ones((13, 1), np.uint8))
        if np.count_nonzero(around & blue) < 8*w:
            continue
        du, dv, u, v = cv2.fitLine(contour, cv2.DIST_L2, 0, .01, .01).ravel()
        yaw = -math.atan(float(dv/du))
        if abs(yaw) > .3:
            continue
        # The right end of the stripe is at the mouth, 0.4 m from road centre.
        mouth = ((far-v-(x+w-u)*dv/du)/scale, (centre-x-w)/scale, yaw)
        markers = []
        for offset in (-.27, .27):
            bay = absolute((offset, .345, 0.), mouth)
            delta = points-np.array(bay[:2])
            markers.append(np.count_nonzero(np.linalg.norm(delta, axis=1) < .21))
        if min(markers) or max(markers) < 6:
            return None
        offset = .27 if markers[0] else -.27
        return absolute((offset, -.40, 0.), mouth)
    return None
