"""Compatibility for the PR13 API; the same projector serves all stations."""
import math

import cv2
import numpy as np

from lane_vision.vision import LaneDetector, Observation

__all__ = ['LaneDetector', 'Observation', 'history_view']


def history_view(debug, edges, pose, active):
    """Append the local map in the current axle frame, only for debug viewers."""
    if not edges.trace or pose is None:
        return debug
    panel = np.zeros((224, debug.shape[1], 3), np.uint8)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    origin = (panel.shape[1]//2, 114)

    def pixels(points):
        x, y = ((np.asarray(points)-pose[:2]) @ np.array([[c, -s], [s, c]])).T
        return np.rint(origin-110*np.column_stack((y, x))).astype(np.int32)

    for color, bgr in [('yellow', (0, 175, 250)), ('white', (255, 170, 0))]:
        for _, _, points in edges.samples[color]:
            cv2.polylines(panel, [pixels(points)], False, bgr)
    cv2.polylines(panel, [pixels([xy for _, xy in edges.trace])], False, (0, 220, 0), 2)
    cv2.arrowedLine(panel, origin, (origin[0], origin[1]-14), (255, 255, 255), 2)
    title = 'Edge map | 110 px/m' + (' | RECOVERY' if active else '')
    cv2.putText(panel, title, (12, 24), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255))
    return cv2.vconcat([debug, panel])
